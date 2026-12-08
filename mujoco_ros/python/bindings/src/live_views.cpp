#include "live_views.hpp"

#include <mujoco/mjxmacro.h>

#include <cstring>
#include <map>
#include <optional>
#include <stdexcept>
#include <type_traits>

namespace mujoco_ros::python {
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
Value Scalar(T v)
{
	Value out;
	out.scalar = true;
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
		out.dtype = DtypeOf<T>::value;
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
};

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
	const FieldDef *field = nullptr;
	for (const auto &candidate : Registry(kind)) {
		if (candidate.name == name) {
			field = &candidate;
			break;
		}
	}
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

} // namespace mujoco_ros::python
