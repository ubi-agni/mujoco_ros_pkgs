#include "live_views.hpp"

#include <mujoco/mjxmacro.h>

#include <pybind11/stl.h>

#include <cmath>
#include <cstring>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <stdexcept>
#include <type_traits>

namespace mujoco_nexus::ros::python {
namespace {

// MuJoCo's own X-macro tables name every field, so the views follow the MuJoCo version this host is built with.
// Macros that name a size in the other struct are spelled MJ_M / MJ_D; evaluated as expressions they read `m` / `d`.
#undef MJ_M
#undef MJ_D
#define MJ_M(n) m->n
#define MJ_D(n) d->n

struct Value
{
	bool scalar       = false;
	bool floating     = false;
	double real       = 0;
	long long integer = 0;
	const char *dtype = nullptr;
	std::vector<py::ssize_t> shape;
	std::vector<unsigned char> bytes;
	// Where the value was read from. Only a write uses it, on the physics thread, to store into that same memory.
	const void *source = nullptr;
};

template <class T>
struct DtypeOf
{
	static constexpr const char *value = nullptr; // e.g. mjContact: not exposed yet
};
template <>
struct DtypeOf<double>
{
	static constexpr const char *value = "float64";
};
template <>
struct DtypeOf<float>
{
	static constexpr const char *value = "float32";
};
template <>
struct DtypeOf<int>
{
	static constexpr const char *value = "int32";
};
template <>
struct DtypeOf<unsigned char>
{
	static constexpr const char *value = "uint8";
};
template <>
struct DtypeOf<unsigned long>
{
	static constexpr const char *value = "uint64";
};

template <class T>
Value Scalar(const T &v)
{
	Value out;
	out.scalar = true;
	out.dtype  = DtypeOf<T>::value;
	out.source = &v;
	if constexpr (std::is_floating_point_v<T>) {
		out.floating = true;
		out.real     = static_cast<double>(v);
	} else {
		out.integer = static_cast<long long>(v);
	}
	return out;
}

template <class T>
Value Array(const T *data, long long rows, long long cols)
{
	Value out;
	if constexpr (DtypeOf<T>::value != nullptr) {
		if (rows < 0 || cols < 0) {
			throw std::runtime_error("the live struct reports a negative array size");
		}
		// MuJoCo leaves arena arrays unallocated (null) while their feature is inactive: report them empty.
		if (data == nullptr) {
			rows = 0;
		}
		out.dtype  = DtypeOf<T>::value;
		out.source = data;
		out.shape.push_back(rows);
		if (cols != 1) {
			out.shape.push_back(cols);
		}
		const std::size_t bytes = sizeof(T) * static_cast<std::size_t>(rows * cols);
		out.bytes.resize(bytes);
		if (bytes > 0) {
			std::memcpy(out.bytes.data(), data, bytes);
		}
	}
	return out;
}

long long SizeOf(const mjModel *m, const mjData *d, std::string name)
{
	bool data_only = false;
	for (const char *prefix : { "MJ_M(", "MJ_D(" }) {
		if (name.rfind(prefix, 0) == 0) {
			data_only = prefix[3] == 'D';
			name      = name.substr(5, name.size() - 6);
		}
	}
	if (!data_only) {
#define X(field)       \
	if (name == #field) \
		return static_cast<long long>(m->field);
		MJMODEL_SIZES
#undef X
	}
#define X(type, field) \
	if (name == #field) \
		return static_cast<long long>(d->field);
	MJDATA_SCALAR
#undef X
	throw std::logic_error("unknown MuJoCo size '" + name + "'");
}

struct FieldDef
{
	std::string name;
	bool supported;
	std::function<Value(const mjModel *, const mjData *)> read;
	// Only the allowlists below are writable; every other field is derived by MuJoCo or an index into its tables.
	bool writable = false;
};

// What env.data lets a caller store: the state, the inputs, and the warmstart. Everything else (kinematics, forces,
// solver output, counters, the arena, plugin pointers) is rebuilt by the next step or corrupts it when overwritten.
bool DataWritable(const std::string &name)
{
	static const std::set<std::string> kNames = { "time",       "qpos",         "qvel",         "act",
		                                           "ctrl",       "qfrc_applied", "xfrc_applied", "mocap_pos",
		                                           "mocap_quat", "eq_active",    "userdata",     "qacc_warmstart" };
	return kNames.count(name) > 0;
}

// What env.model lets a caller store inside lock(): continuous parameters of bodies, geoms, sites, joints, dofs,
// actuators, tendons, equality constraints and cameras. These are the values Studio copies back into its spec before a
// recompile, so a stored value survives attach, detach and spec edits. Types, ids, addresses, sizes and names stay
// read-only: a wrong index crashes the physics thread.
bool ModelWritable(const std::string &name)
{
	// clang-format off
	static const std::set<std::string> kNames = {
		"body_pos", "body_quat", "body_ipos", "body_iquat", "body_mass", "body_inertia", "body_user",
		"geom_size", "geom_pos", "geom_quat", "geom_friction", "geom_solref", "geom_solimp", "geom_solmix", "geom_margin", "geom_gap", "geom_rgba", "geom_user",
		"site_pos", "site_quat", "site_size", "site_rgba", "site_user",
		"jnt_pos", "jnt_axis", "jnt_stiffness", "jnt_range", "jnt_solref", "jnt_solimp", "jnt_margin", "jnt_user",
		"qpos_spring",
		"dof_armature", "dof_damping", "dof_frictionloss", "dof_solref", "dof_solimp",
		"actuator_gear", "actuator_gainprm", "actuator_biasprm", "actuator_dynprm", "actuator_ctrlrange", "actuator_forcerange", "actuator_actrange", "actuator_user",
		"tendon_stiffness", "tendon_damping", "tendon_frictionloss", "tendon_range", "tendon_lengthspring", "tendon_width", "tendon_margin", "tendon_solref_lim", "tendon_solimp_lim", "tendon_solref_fri", "tendon_solimp_fri", "tendon_user",
		"eq_data", "eq_solref", "eq_solimp",
		"cam_pos", "cam_quat", "cam_fovy", "cam_user"
	};
	// clang-format on
	return kNames.count(name) > 0;
}

std::vector<FieldDef> BuildModelFields()
{
	std::vector<FieldDef> fields;
#define X(field) fields.push_back({ #field, true, [](const mjModel *m, const mjData *) { return Scalar(m->field); } });
	MJMODEL_SIZES
#undef X
#define X(type, field, nr, nc)                                                         \
	fields.push_back({                                                                  \
		#field, DtypeOf<type>::value != nullptr, [](const mjModel *m, const mjData *d) { \
			return Array<type>(m->field, SizeOf(m, d, #nr), static_cast<long long>(nc));  \
		}                                                                                \
	});
	MJMODEL_POINTERS
#undef X
	for (auto &field : fields) {
		field.writable = ModelWritable(field.name);
	}
	return fields;
}

std::vector<FieldDef> BuildDataFields()
{
	std::vector<FieldDef> fields;
#define X(type, field) \
	fields.push_back({ #field, true, [](const mjModel *, const mjData *d) { return Scalar(d->field); } });
	MJDATA_SCALAR
#undef X
#define X(type, field, nr, nc)                                                         \
	fields.push_back({                                                                  \
		#field, DtypeOf<type>::value != nullptr, [](const mjModel *m, const mjData *d) { \
			return Array<type>(d->field, SizeOf(m, d, #nr), static_cast<long long>(nc));  \
		}                                                                                \
	});
	MJDATA_POINTERS
#undef X
#define X(type, field, nr, nc)                                                         \
	fields.push_back({                                                                  \
		#field, DtypeOf<type>::value != nullptr, [](const mjModel *m, const mjData *d) { \
			return Array<type>(d->field, SizeOf(m, d, #nr), static_cast<long long>(nc));  \
		}                                                                                \
	});
	MJDATA_ARENA_POINTERS
#undef X
	// MJDATA_VECTOR holds inline arrays; the solver, warning and timer statistics are structs and stay unexposed.
	fields.push_back({ "solver_niter", true,
	                   [](const mjModel *, const mjData *d) { return Array<int>(d->solver_niter, mjNISLAND, 1); } });
	fields.push_back({ "solver_nnz", true,
	                   [](const mjModel *, const mjData *d) { return Array<int>(d->solver_nnz, mjNISLAND, 1); } });
	fields.push_back({ "solver_fwdinv", true,
	                   [](const mjModel *, const mjData *d) { return Array<double>(d->solver_fwdinv, 2, 1); } });
	fields.push_back(
	    { "energy", true, [](const mjModel *, const mjData *d) { return Array<double>(d->energy, 2, 1); } });
	for (auto &field : fields) {
		field.writable = DataWritable(field.name);
	}
	return fields;
}

std::vector<FieldDef> BuildOptionFields()
{
	std::vector<FieldDef> fields;
#define X(type, field, n) \
	fields.push_back({ #field, true, [](const mjModel *m, const mjData *) { return Scalar(m->opt.field); } });
#define XVEC(type, field, n) \
	fields.push_back({ #field, true, [](const mjModel *m, const mjData *) { return Array<type>(m->opt.field, n, 1); } });
	MJOPTION_FIELDS
#undef X
#undef XVEC
	return fields;
}

std::vector<FieldDef> BuildStatisticFields()
{
	std::vector<FieldDef> fields;
#define X(field, n) \
	fields.push_back({ #field, true, [](const mjModel *m, const mjData *) { return Scalar(m->stat.field); } });
#define XVEC(field, n) \
	fields.push_back(   \
	    { #field, true, [](const mjModel *m, const mjData *) { return Array<double>(m->stat.field, n, 1); } });
	MJSTATISTIC_FIELDS
#undef X
#undef XVEC
	return fields;
}

const std::vector<FieldDef> &Registry(ViewKind kind)
{
	static const std::vector<FieldDef> model = BuildModelFields();
	static const std::vector<FieldDef> data  = BuildDataFields();
	static const std::vector<FieldDef> opt   = BuildOptionFields();
	static const std::vector<FieldDef> stat  = BuildStatisticFields();
	switch (kind) {
		case ViewKind::kModel:
			return model;
		case ViewKind::kData:
			return data;
		case ViewKind::kOption:
			return opt;
		case ViewKind::kStatistic:
			return stat;
	}
	throw std::logic_error("unknown view kind");
}

const FieldDef *FindField(ViewKind kind, const std::string &name)
{
	for (const auto &candidate : Registry(kind)) {
		if (candidate.name == name) {
			return &candidate;
		}
	}
	return nullptr;
}

} // namespace

std::vector<std::string> ViewFieldNames(ViewKind kind)
{
	std::vector<std::string> names;
	if (kind == ViewKind::kModel) {
		names = { "opt", "stat" };
	}
	for (const auto &field : Registry(kind)) {
		if (field.supported) {
			names.push_back(field.name);
		}
	}
	return names;
}

py::object ReadViewField(ViewKind kind, const std::string &name, const BorrowFn &borrow)
{
	const FieldDef *field = FindField(kind, name);
	if (field == nullptr) {
		throw py::attribute_error("no MuJoCo field named '" + name + "'");
	}
	if (!field->supported) {
		PyErr_SetString(PyExc_NotImplementedError, ("the live view does not expose '" + name + "' yet").c_str());
		throw py::error_already_set();
	}
	Value value;
	{
		py::gil_scoped_release release;
		borrow([&](const mjModel *m, const mjData *d) { value = field->read(m, d); });
	}
	if (value.scalar) {
		return value.floating ? py::object(py::float_(value.real)) : py::object(py::int_(value.integer));
	}
	py::array array{ py::dtype(value.dtype), value.shape, value.bytes.data() };
	array.attr("setflags")(py::arg("write") = false);
	return std::move(array);
}

namespace {

// What Python handed over, flattened so the physics thread needs no GIL. Floats and integers stay apart so a
// fractional value is never truncated into an integer field.
struct WriteInput
{
	std::vector<py::ssize_t> shape;
	bool floating = false;
	std::vector<double> reals;
	std::vector<long long> ints;
};

WriteInput ParseWriteInput(const py::object &value)
{
	const py::object numpy = py::module_::import("numpy");
	const py::array array  = numpy.attr("asarray")(value);
	const char kind        = py::cast<std::string>(array.attr("dtype").attr("kind")).at(0);
	WriteInput input;
	for (py::ssize_t i = 0; i < array.ndim(); ++i) {
		input.shape.push_back(array.shape(i));
	}
	const py::object flat = array.attr("reshape")(-1);
	if (kind == 'f') {
		input.floating = true;
		input.reals    = py::cast<std::vector<double>>(flat.attr("astype")("float64").attr("tolist")());
	} else if (kind == 'i' || kind == 'u' || kind == 'b') {
		input.ints = py::cast<std::vector<long long>>(flat.attr("astype")("int64").attr("tolist")());
	} else {
		throw py::type_error("a model or data value must be a number or an array of numbers");
	}
	return input;
}

template <class T>
std::vector<T> Convert(const WriteInput &input, const std::string &name)
{
	const std::size_t n = input.floating ? input.reals.size() : input.ints.size();
	std::vector<T> out(n);
	for (std::size_t i = 0; i < n; ++i) {
		if constexpr (std::is_floating_point_v<T>) {
			const double v = input.floating ? input.reals[i] : static_cast<double>(input.ints[i]);
			// A NaN or infinity would poison the next step of a running simulation.
			if (!std::isfinite(v) || std::abs(v) > static_cast<double>(std::numeric_limits<T>::max())) {
				throw std::invalid_argument("'" + name + "' needs finite values representable in the field's type");
			}
			out[i] = static_cast<T>(v);
		} else {
			long long v = 0;
			if (input.floating) {
				const double r = input.reals[i];
				if (!std::isfinite(r) || r != std::floor(r) || std::abs(r) >= 9.2e18) {
					throw std::invalid_argument("'" + name + "' is an integer field: got " + std::to_string(r));
				}
				v = static_cast<long long>(r);
			} else {
				v = input.ints[i];
			}
			const bool in_range = std::is_signed_v<T> ?
			                          (v >= static_cast<long long>(std::numeric_limits<T>::min()) &&
			                           v <= static_cast<long long>(std::numeric_limits<T>::max())) :
			                          (v >= 0 && static_cast<unsigned long long>(v) <=
			                                         static_cast<unsigned long long>(std::numeric_limits<T>::max()));
			if (!in_range) {
				throw std::invalid_argument("'" + name + "' value " + std::to_string(v) + " is out of range");
			}
			out[i] = static_cast<T>(v);
		}
	}
	return out;
}

// Converts and checks every value now; the returned store is a plain copy that cannot fail.
template <class T>
std::function<void()> PrepareStore(const Value &live, const WriteInput &input, const std::string &name)
{
	auto converted     = std::make_shared<const std::vector<T>>(Convert<T>(input, name));
	const void *target = live.source;
	return [converted, target] {
		if (!converted->empty()) {
			// The pointer is the live model or data's own, which the caller reached through a mutable borrow.
			std::memcpy(const_cast<void *>(target), converted->data(), converted->size() * sizeof(T));
		}
	};
}

} // namespace

namespace {

// Validates `input` against the live field and returns the store that applies it; nothing is written here.
std::function<void()> PrepareWrite(const FieldDef &field, const std::string &name, const WriteInput &input,
                                   const mjModel *m, const mjData *d)
{
	const Value live = field.read(m, d);
	if (live.dtype == nullptr) {
		throw std::runtime_error("'" + name + "' cannot be written");
	}
	if (live.shape != input.shape) {
		auto text = [](const std::vector<py::ssize_t> &shape) {
			std::string out = "(";
			for (const auto n : shape) {
				out += std::to_string(n) + ",";
			}
			return out + ")";
		};
		throw std::invalid_argument("'" + name + "' has shape " + text(live.shape) + " in the live model, got " +
		                            text(input.shape));
	}
	const std::string dtype = live.dtype;
	if (dtype == "float64") {
		return PrepareStore<double>(live, input, name);
	} else if (dtype == "float32") {
		return PrepareStore<float>(live, input, name);
	} else if (dtype == "int32") {
		return PrepareStore<int>(live, input, name);
	} else if (dtype == "uint8") {
		return PrepareStore<unsigned char>(live, input, name);
	} else if (dtype == "uint64") {
		return PrepareStore<unsigned long>(live, input, name);
	}
	throw std::runtime_error("'" + name + "' cannot be written");
}

const FieldDef &WritableField(ViewKind kind, const std::string &name)
{
	const FieldDef *field = FindField(kind, name);
	if (field == nullptr) {
		throw py::attribute_error("no MuJoCo field named '" + name + "'");
	}
	if (!field->supported) {
		PyErr_SetString(PyExc_NotImplementedError, ("the live view does not expose '" + name + "' yet").c_str());
		throw py::error_already_set();
	}
	if (!field->writable) {
		throw std::runtime_error("'" + name +
		                         "' is derived by MuJoCo, an index or a size, and cannot be written; only the "
		                         "documented parameters of env.model and the state and input arrays of env.data "
		                         "can be stored");
	}
	return *field;
}

} // namespace

void WriteViewField(ViewKind kind, const std::string &name, const py::object &value, const EditFn &edit)
{
	const FieldDef &field  = WritableField(kind, name);
	const WriteInput input = ParseWriteInput(value);
	py::gil_scoped_release release;
	edit([&](mjModel *m, mjData *d) { PrepareWrite(field, name, input, m, d)(); }, kind != ViewKind::kData);
}

StagedWrite StageViewWrite(ViewKind kind, const std::string &name, const py::object &value)
{
	const FieldDef &field = WritableField(kind, name);
	auto input            = std::make_shared<const WriteInput>(ParseWriteInput(value));
	return [&field, name, input](const mjModel *m, const mjData *d) { return PrepareWrite(field, name, *input, m, d); };
}

} // namespace mujoco_nexus::ros::python
