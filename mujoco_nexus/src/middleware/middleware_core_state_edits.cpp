#include <mujoco_nexus/middleware/middleware_core.hpp>

#include "model_edit_validation.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <thread>

// The state-edit half of MiddlewareCore: attach/detach, body/geom/equality-constraint get/set, initial joint states.
// Split out of middleware_core.cpp for size only; the interface and the seam stay on MiddlewareCore (ADR b657).
namespace mujoco_nexus::middleware {

using namespace detail;

namespace {

/// Refuses before any host mutation. Throws so an Attach/Detach caller never mistakes a refusal for success.
void RequireAdminHash(IControlBackend &backend, const std::string &admin_hash, const char *request)
{
	if (backend.ControlVerifyAdminHash(admin_hash)) {
		return;
	}
	const std::string message = std::string("Unauthorized ") + request + " request detected. Ignoring request";
	backend.ControlLogError(message);
	throw std::runtime_error(message);
}

} // namespace

std::string MiddlewareCore::AttachFromString(const std::string &mjcf, const std::string &parent_name,
                                             const std::string &admin_hash)
{
	auto &backend = Backend();
	RequireAdminHash(backend, admin_hash, "attach");
	return backend.ControlAttachFromString(mjcf, parent_name);
}

std::string MiddlewareCore::AttachFromPath(const std::string &path, const std::string &parent_name,
                                           const std::string &admin_hash)
{
	auto &backend = Backend();
	RequireAdminHash(backend, admin_hash, "attach");
	return backend.ControlAttachFromPath(path, parent_name);
}

std::string MiddlewareCore::AttachFromSpec(mjSpec *child, const std::string &parent_name, const std::string &admin_hash)
{
	auto &backend = Backend();
	RequireAdminHash(backend, admin_hash, "attach");
	return backend.ControlAttachFromSpec(child, parent_name);
}

void MiddlewareCore::DetachBody(const std::string &body_name, const std::string &admin_hash)
{
	auto &backend = Backend();
	RequireAdminHash(backend, admin_hash, "detach");
	backend.ControlDetachBody(body_name);
}

namespace {

// Long enough for a paused host to run its next update; Studio skips updates entirely while e.g. a file dialog is open.
constexpr auto kModelEditTimeout = std::chrono::seconds(5);

/// The legacy lookup: a body by name, else the parent body of a geom of that name. Throws std::invalid_argument.
int ResolveBody(const mjModel &model, const std::string &name)
{
	if (name.empty()) {
		throw std::invalid_argument("body name is empty");
	}
	const int body = mj_name2id(&model, mjOBJ_BODY, name.c_str());
	if (body >= 0) {
		return body;
	}
	const int geom = mj_name2id(&model, mjOBJ_GEOM, name.c_str());
	if (geom < 0) {
		throw std::invalid_argument("'" + name + "' is neither a body nor a geom of the model");
	}
	return model.geom_bodyid[geom];
}

struct FreeJointAddress
{
	int qpos = 0;
	int dof  = 0;
};

/// Pose, twist and reset are free-joint writes: the body must have exactly one joint and it must be free.
FreeJointAddress RequireFreeJoint(const mjModel &model, int body, const std::string &who)
{
	const int count = model.body_jntnum[body];
	if (count == 0) {
		throw std::invalid_argument(who + " has no joints; pose, twist and reset_qpos need a free joint");
	}
	if (count > 1) {
		throw std::invalid_argument(who + " has " + std::to_string(count) +
		                            " joints; pose, twist and reset_qpos are only supported with a single free joint");
	}
	const int joint = model.body_jntadr[body];
	if (model.jnt_type[joint] != mjJNT_FREE) {
		throw std::invalid_argument(who + " has no free joint; pose, twist and reset_qpos do not support other types");
	}
	return { model.jnt_qposadr[joint], model.jnt_dofadr[joint] };
}

/// Name an edit batch can address a body by.
std::string BodyEditName(const mjModel &model, int body, const std::string &who)
{
	const char *name = mj_id2name(&model, mjOBJ_BODY, body);
	if (name == nullptr || *name == '\0') {
		throw std::invalid_argument(who + " belongs to an unnamed body; model edits are keyed by name");
	}
	return name;
}

/// Throws std::invalid_argument naming the first offender of `batch`, so a request is refused before any stage runs.
void RequireValidBatch(const mjModel &model, const ModelEditBatch &batch)
{
	const std::string reason = ValidateModelEditBatch(model, batch);
	if (!reason.empty()) {
		throw std::invalid_argument(reason);
	}
}

struct BodyPlan
{
	ModelEditBatch batch;
	bool writes_data = false;
};

BodyPlan PlanBodyState(const mjModel &model, const BodyStateEdit &edit)
{
	const std::string who = "body '" + edit.body + "'";
	if (!edit.pose && !edit.twist && !edit.mass && !edit.reset_qpos) {
		throw std::invalid_argument(who + " request sets no field");
	}
	const int body = ResolveBody(model, edit.body);
	BodyPlan plan;
	if (edit.pose || edit.twist || edit.reset_qpos) {
		RequireFreeJoint(model, body, who);
		if (edit.pose) {
			const auto &pose = *edit.pose;
			const std::array<double, 4> quat{ pose[3], pose[4], pose[5], pose[6] };
			if (!AllFinite(pose) || QuatNorm(quat) < mjMINVAL) {
				throw std::invalid_argument(who + " pose must be finite with a non-zero quaternion");
			}
		}
		if (edit.twist && !AllFinite(*edit.twist)) {
			throw std::invalid_argument(who + " twist must be finite");
		}
		plan.writes_data = true;
	}
	if (edit.mass) {
		plan.batch.body_edits.push_back(
		    { BodyEditName(model, body, who), edit.mass, std::nullopt, std::nullopt, std::nullopt });
		RequireValidBatch(model, plan.batch);
	}
	return plan;
}

/// Writes the free-joint pose, twist and reset of an already planned request. Checks again first: a write cannot be
/// undone, and the model may have changed since the plan.
void WriteBodyData(const mjModel &model, mjData &data, const BodyStateEdit &edit)
{
	const std::string who        = "body '" + edit.body + "'";
	const FreeJointAddress joint = RequireFreeJoint(model, ResolveBody(model, edit.body), who);
	mjtNum *qpos                 = data.qpos + joint.qpos;
	mjtNum *qvel                 = data.qvel + joint.dof;
	if (edit.reset_qpos) {
		mju_copy(qpos, model.qpos0 + joint.qpos, 7);
		if (!edit.twist) {
			mju_zero(qvel, 6);
		}
	} else if (edit.pose) {
		mju_copy(qpos, edit.pose->data(), 7);
		mju_normalize4(qpos + 3);
	}
	if (edit.twist) {
		mju_copy(qvel, edit.twist->data(), 6);
	}
}

/// Submits `batch` and waits for the physics thread to apply it. Throws std::runtime_error when it is rejected, or
/// when no update ran in time (the batch may still be applied then).
void ApplyBatchAndWait(MiddlewareCore &core, const ModelEditBatch &batch)
{
	const ModelEditBatchId id = core.SubmitModelEditBatch(batch);
	const auto deadline       = std::chrono::steady_clock::now() + kModelEditTimeout;
	for (;;) {
		if (const auto result = core.PollModelEditBatch(id)) {
			if (!result->ok) {
				throw std::runtime_error("model edit rejected: " + result->reason);
			}
			return;
		}
		if (std::chrono::steady_clock::now() > deadline) {
			throw std::runtime_error("Timed out waiting for the physics thread to apply the model edit; it may still be "
			                         "applied");
		}
		std::this_thread::sleep_for(std::chrono::milliseconds(1));
	}
}

bool IsPrimitiveGeomType(int type)
{
	return type == mjGEOM_PLANE || type == mjGEOM_SPHERE || type == mjGEOM_CAPSULE || type == mjGEOM_ELLIPSOID ||
	       type == mjGEOM_CYLINDER || type == mjGEOM_BOX;
}

struct GeomPlan
{
	ModelEditBatch batch;
	/// Empty when the request changes no type or size.
	std::function<void(mjSpec &)> spec_edit;
};

GeomPlan PlanGeomProperties(const mjModel &model, const GeomPropertiesEdit &edit)
{
	const std::string who = "geom '" + edit.geom + "'";
	if (!edit.body_mass && !edit.friction && !edit.type && !edit.size) {
		throw std::invalid_argument(who + " request sets no field");
	}
	const int geom = edit.geom.empty() ? -1 : mj_name2id(&model, mjOBJ_GEOM, edit.geom.c_str());
	if (geom < 0) {
		throw std::invalid_argument("unknown geom '" + edit.geom + "'");
	}
	const int current_type = model.geom_type[geom];
	// An unchanged type is no request for a recompile, whatever it is.
	const bool changes_type = edit.type && *edit.type != current_type;
	if (changes_type) {
		if (!IsPrimitiveGeomType(*edit.type)) {
			throw std::invalid_argument(who + " type " + std::to_string(*edit.type) +
			                            " is not one of plane, sphere, capsule, ellipsoid, cylinder, box");
		}
		if (!IsPrimitiveGeomType(current_type)) {
			throw std::invalid_argument(who + " takes its shape from an asset (mesh, heightfield or sdf); its type cannot "
			                                  "change");
		}
	}
	const int final_type = changes_type ? *edit.type : current_type;
	bool changes_size    = false;
	if (edit.size) {
		if (!AllFinite(*edit.size) ||
		    std::any_of(edit.size->begin(), edit.size->end(), [](double v) { return v < 0.0; })) {
			throw std::invalid_argument(who + " size must be finite and non-negative");
		}
		if (!IsPrimitiveGeomType(final_type)) {
			throw std::invalid_argument(who +
			                            " takes its size from an asset (mesh, heightfield or sdf); it cannot be set");
		}
		for (int i = 0; i < 3; ++i) {
			changes_size = changes_size || (*edit.size)[static_cast<std::size_t>(i)] != model.geom_size[3 * geom + i];
		}
	}

	GeomPlan plan;
	if (edit.body_mass) {
		plan.batch.body_edits.push_back({ BodyEditName(model, model.geom_bodyid[geom], who), edit.body_mass, std::nullopt,
		                                  std::nullopt, std::nullopt });
	}
	if (edit.friction) {
		plan.batch.geom_edits.push_back({ edit.geom, edit.friction });
	}
	if (!plan.batch.body_edits.empty() || !plan.batch.geom_edits.empty()) {
		RequireValidBatch(model, plan.batch);
	}
	if (changes_type || changes_size) {
		std::optional<int> type;
		if (changes_type) {
			type = *edit.type;
		}
		std::optional<std::array<double, 3>> size;
		if (changes_size) {
			size = edit.size;
		}
		plan.spec_edit = [name = edit.geom, type, size](mjSpec &spec) {
			mjsElement *element = mjs_findElement(&spec, mjOBJ_GEOM, name.c_str());
			if (element == nullptr) {
				throw std::runtime_error("geom '" + name + "' does not exist in the spec");
			}
			mjsGeom *geom = mjs_asGeom(element);
			// The compiler derives the size (and pose) of a fromto geom, so a size written here would silently not apply.
			if (size && !std::isnan(geom->fromto[0])) {
				throw std::runtime_error("geom '" + name + "' is defined by fromto; its size cannot be set");
			}
			if (type) {
				geom->type = static_cast<mjtGeom>(*type);
			}
			if (size) {
				std::copy(size->begin(), size->end(), geom->size);
			}
		};
	}
	return plan;
}

/// A setter waits for the physics thread, which would be this one.
void RequireOffPhysicsThread(IControlBackend &backend, const char *request)
{
	if (backend.ControlOnPhysicsThread()) {
		throw std::logic_error(std::string(request) + " cannot run inside a physics callback: it waits for the physics "
		                                              "thread");
	}
}

} // namespace

void MiddlewareCore::SetBodyState(const BodyStateEdit &edit, const std::string &admin_hash)
{
	auto &backend = Backend();
	RequireAdminHash(backend, admin_hash, "body state");
	RequireOffPhysicsThread(backend, "A body state edit");
	BodyPlan plan;
	backend.ControlReadModel([&](const mjModel &model, const mjData &) { plan = PlanBodyState(model, edit); });
	if (edit.reset_qpos && edit.pose) {
		backend.ControlLogWarn("set_pose and reset_qpos were both passed. reset_qpos will overwrite the custom pose!");
	}
	// A body request has no spec stage: mass is a batch edit, and the data writes come last.
	if (!plan.batch.body_edits.empty()) {
		ApplyBatchAndWait(*this, plan.batch);
	}
	if (plan.writes_data) {
		backend.ControlApplyDataEdits([&](mjModel *model, mjData *data) {
			WriteBodyData(*model, *data, edit);
			// Derived poses must follow the write: a paused host steps nothing that would refresh them.
			mj_forward(model, data);
		});
	}
}

BodyState MiddlewareCore::GetBodyState(const std::string &name, const std::string &admin_hash)
{
	auto &backend = Backend();
	RequireAdminHash(backend, admin_hash, "body state");
	BodyState state;
	backend.ControlReadModel([&](const mjModel &model, const mjData &data) {
		const int body       = ResolveBody(model, name);
		const char *resolved = mj_id2name(&model, mjOBJ_BODY, body);
		state.name           = resolved != nullptr ? resolved : "";
		state.mass           = model.body_mass[body];
		// A single free joint reports its own coordinates; any other body its Cartesian state.
		if (model.body_jntnum[body] == 1 && model.jnt_type[model.body_jntadr[body]] == mjJNT_FREE) {
			const int joint = model.body_jntadr[body];
			std::copy_n(data.qpos + model.jnt_qposadr[joint], 7, state.pose.begin());
			std::copy_n(data.qvel + model.jnt_dofadr[joint], 6, state.twist.begin());
		} else {
			std::copy_n(data.xpos + 3 * body, 3, state.pose.begin());
			std::copy_n(data.xquat + 4 * body, 4, state.pose.begin() + 3);
			std::copy_n(data.cvel + 6 * body, 6, state.twist.begin());
		}
	});
	return state;
}

void MiddlewareCore::SetGeomProperties(const GeomPropertiesEdit &edit, const std::string &admin_hash)
{
	auto &backend = Backend();
	RequireAdminHash(backend, admin_hash, "geom properties");
	RequireOffPhysicsThread(backend, "A geom properties edit");
	GeomPlan plan;
	backend.ControlReadModel([&](const mjModel &model, const mjData &) { plan = PlanGeomProperties(model, edit); });
	// Spec first: the recompile replaces the model, and the batch then lands on the new one.
	if (plan.spec_edit) {
		backend.ControlEditSpec(plan.spec_edit);
	}
	if (!plan.batch.body_edits.empty() || !plan.batch.geom_edits.empty()) {
		try {
			ApplyBatchAndWait(*this, plan.batch);
		} catch (const std::exception &e) {
			if (plan.spec_edit) {
				throw std::runtime_error(std::string("geom type/size was applied, but the following model edit failed: ") +
				                         e.what());
			}
			throw;
		}
	}
}

GeomProperties MiddlewareCore::GetGeomProperties(const std::string &geom_name, const std::string &admin_hash)
{
	auto &backend = Backend();
	RequireAdminHash(backend, admin_hash, "geom properties");
	GeomProperties properties;
	backend.ControlReadModel([&](const mjModel &model, const mjData &) {
		const int geom = geom_name.empty() ? -1 : mj_name2id(&model, mjOBJ_GEOM, geom_name.c_str());
		if (geom < 0) {
			throw std::invalid_argument("unknown geom '" + geom_name + "'");
		}
		properties.body_mass = model.body_mass[model.geom_bodyid[geom]];
		properties.type      = model.geom_type[geom];
		std::copy_n(model.geom_friction + 3 * geom, 3, properties.friction.begin());
		std::copy_n(model.geom_size + 3 * geom, 3, properties.size.begin());
	});
	return properties;
}

namespace {

enum class EqKind
{
	kWeld,
	kConnect,
	kJoint,
	kTendon
};

EqKind RequireSupportedEqType(int type, const std::string &who)
{
	switch (type) {
		case mjEQ_WELD:
			return EqKind::kWeld;
		case mjEQ_CONNECT:
			return EqKind::kConnect;
		case mjEQ_JOINT:
			return EqKind::kJoint;
		case mjEQ_TENDON:
			return EqKind::kTendon;
		default:
			throw std::invalid_argument(who + " has type " + std::to_string(type) +
			                            ", which is not one of weld, connect, joint, tendon");
	}
}

/// Type of the objects a constraint's elements name.
mjtObj EqElementType(const mjModel &model, int eq, EqKind kind)
{
	switch (kind) {
		case EqKind::kJoint:
			return mjOBJ_JOINT;
		case EqKind::kTendon:
			return mjOBJ_TENDON;
		default:
			return static_cast<mjtObj>(model.eq_objtype[eq]) == mjOBJ_SITE ? mjOBJ_SITE : mjOBJ_XBODY;
	}
}

int ResolveEq(const mjModel &model, const std::string &name)
{
	const int eq = name.empty() ? -1 : mj_name2id(&model, mjOBJ_EQUALITY, name.c_str());
	if (eq < 0) {
		throw std::invalid_argument("unknown equality constraint '" + name + "'");
	}
	return eq;
}

std::string EqElementName(const mjModel &model, int eq, int index, EqKind kind)
{
	const int id       = index == 0 ? model.eq_obj1id[eq] : model.eq_obj2id[eq];
	const char *result = mj_id2name(&model, EqElementType(model, eq, kind), id);
	return result != nullptr ? result : "";
}

struct EqPlan
{
	/// Empty when no element changes.
	std::function<void(mjSpec &)> spec_edit;
	bool writes_values = false;
};

EqPlan PlanEqConstraint(const mjModel &model, const EqConstraintEdit &edit)
{
	const std::string who = "equality constraint '" + edit.name + "'";
	const int eq          = ResolveEq(model, edit.name);
	const EqKind kind     = RequireSupportedEqType(model.eq_type[eq], who);
	if (edit.type != model.eq_type[eq]) {
		throw std::invalid_argument(who + " is of type " + std::to_string(model.eq_type[eq]) + ", not " +
		                            std::to_string(edit.type));
	}
	if (!edit.active && !edit.solver_params && !edit.element1 && !edit.element2 && !edit.torquescale && !edit.anchor &&
	    !edit.relpose && !edit.polycoef) {
		throw std::invalid_argument(who + " request sets no field");
	}
	const bool weld = kind == EqKind::kWeld;
	if (edit.torquescale && !weld) {
		throw std::invalid_argument(who + " has no torquescale; only weld constraints do");
	}
	if (edit.relpose && !weld) {
		throw std::invalid_argument(who + " has no relpose; only weld constraints do");
	}
	if (edit.anchor && !weld && kind != EqKind::kConnect) {
		throw std::invalid_argument(who + " has no anchor; only weld and connect constraints do");
	}
	if (edit.polycoef && kind != EqKind::kJoint && kind != EqKind::kTendon) {
		throw std::invalid_argument(who + " has no polycoef; only joint and tendon constraints do");
	}
	if ((edit.solver_params && !AllFinite(*edit.solver_params)) || (edit.anchor && !AllFinite(*edit.anchor)) ||
	    (edit.polycoef && !AllFinite(*edit.polycoef)) || (edit.torquescale && !std::isfinite(*edit.torquescale))) {
		throw std::invalid_argument(who + " values must be finite");
	}
	if (edit.relpose) {
		const std::array<double, 4> quat{ (*edit.relpose)[3], (*edit.relpose)[4], (*edit.relpose)[5],
			                               (*edit.relpose)[6] };
		if (!AllFinite(*edit.relpose) || QuatNorm(quat) < mjMINVAL) {
			throw std::invalid_argument(who + " relpose must be finite with a non-zero quaternion");
		}
	}

	const mjtObj element_type = EqElementType(model, eq, kind);
	std::array<std::optional<std::string>, 2> renames;
	const std::array<const std::optional<std::string> *, 2> requested{ &edit.element1, &edit.element2 };
	for (int i = 0; i < 2; ++i) {
		const auto &name = *requested[static_cast<std::size_t>(i)];
		if (!name) {
			continue;
		}
		if (name->empty() || mj_name2id(&model, element_type, name->c_str()) < 0) {
			throw std::invalid_argument(who + " element" + std::to_string(i + 1) + " '" + *name + "' is not a " +
			                            mju_type2Str(element_type) + " of the model");
		}
		if (*name != EqElementName(model, eq, i, kind)) {
			renames[static_cast<std::size_t>(i)] = *name;
		}
	}

	EqPlan plan;
	plan.writes_values =
	    edit.active || edit.solver_params || edit.torquescale || edit.anchor || edit.relpose || edit.polycoef;
	if (renames[0] || renames[1]) {
		plan.spec_edit = [name = edit.name, renames](mjSpec &spec) {
			mjsElement *element = mjs_findElement(&spec, mjOBJ_EQUALITY, name.c_str());
			if (element == nullptr) {
				throw std::runtime_error("equality constraint '" + name + "' does not exist in the spec");
			}
			mjsEquality *equality = mjs_asEquality(element);
			if (renames[0]) {
				mjs_setString(equality->name1, renames[0]->c_str());
			}
			if (renames[1]) {
				mjs_setString(equality->name2, renames[1]->c_str());
			}
		};
	}
	return plan;
}

/// Writes the values of an already planned request. Checks again first: a write cannot be undone, and the model may
/// have changed since the plan.
void WriteEqValues(mjModel &model, mjData &data, const EqConstraintEdit &edit)
{
	const int eq      = ResolveEq(model, edit.name);
	const EqKind kind = RequireSupportedEqType(model.eq_type[eq], "equality constraint '" + edit.name + "'");
	if (edit.type != model.eq_type[eq]) {
		throw std::invalid_argument("equality constraint '" + edit.name + "' changed its type since the request");
	}
	mjtNum *values = model.eq_data + eq * mjNEQDATA;
	if (edit.anchor) {
		mju_copy(values, edit.anchor->data(), 3);
	}
	if (edit.polycoef) {
		mju_copy(values, edit.polycoef->data(), 5);
	}
	if (edit.relpose) {
		mju_copy(values + 3, edit.relpose->data(), 7);
		// A weld compiled without a relpose is flagged in the last slot and re-derived by mj_setConst; an explicit one
		// must not be overwritten by it.
		values[mjNEQDATA - 1] = 0;
	}
	if (edit.torquescale && kind == EqKind::kWeld) {
		values[10] = *edit.torquescale;
	}
	if (edit.solver_params) {
		mju_copy(model.eq_solimp + eq * mjNIMP, edit.solver_params->data(), mjNIMP);
		mju_copy(model.eq_solref + eq * mjNREF, edit.solver_params->data() + mjNIMP, mjNREF);
	}
	if (edit.active) {
		data.eq_active[eq] = *edit.active ? 1 : 0;
	}
}

} // namespace

void MiddlewareCore::SetEqConstraint(const EqConstraintEdit &edit, const std::string &admin_hash)
{
	auto &backend = Backend();
	RequireAdminHash(backend, admin_hash, "equality constraint");
	RequireOffPhysicsThread(backend, "An equality constraint edit");
	EqPlan plan;
	backend.ControlReadModel([&](const mjModel &model, const mjData &) { plan = PlanEqConstraint(model, edit); });
	// Spec first: the recompile replaces the model, and the values then land on the new one.
	if (plan.spec_edit) {
		backend.ControlEditSpec(plan.spec_edit);
	}
	if (plan.writes_values) {
		try {
			backend.ControlApplyModelEdits([&](mjModel *model, mjData *data) { WriteEqValues(*model, *data, edit); });
		} catch (const std::exception &e) {
			if (plan.spec_edit) {
				throw std::runtime_error(
				    std::string("equality elements were applied, but the following value edit failed: ") + e.what());
			}
			throw;
		}
	}
}

EqConstraint MiddlewareCore::GetEqConstraint(const std::string &name, const std::string &admin_hash)
{
	auto &backend = Backend();
	RequireAdminHash(backend, admin_hash, "equality constraint");
	EqConstraint result;
	backend.ControlReadModel([&](const mjModel &model, const mjData &data) {
		const int eq         = ResolveEq(model, name);
		const EqKind kind    = RequireSupportedEqType(model.eq_type[eq], "equality constraint '" + name + "'");
		const mjtNum *values = model.eq_data + eq * mjNEQDATA;
		result.type          = model.eq_type[eq];
		result.active        = data.eq_active[eq] != 0;
		std::copy_n(model.eq_solimp + eq * mjNIMP, mjNIMP, result.solver_params.begin());
		std::copy_n(model.eq_solref + eq * mjNREF, mjNREF, result.solver_params.begin() + mjNIMP);
		result.element1 = EqElementName(model, eq, 0, kind);
		result.element2 = EqElementName(model, eq, 1, kind);
		if (kind == EqKind::kWeld || kind == EqKind::kConnect) {
			std::copy_n(values, 3, result.anchor.begin());
		}
		if (kind == EqKind::kWeld) {
			std::copy_n(values + 3, 7, result.relpose.begin());
			result.torquescale = values[10];
		}
		if (kind == EqKind::kJoint || kind == EqKind::kTendon) {
			std::copy_n(values, 5, result.polycoef.begin());
		}
	});
	return result;
}

namespace {

// Value counts by joint type; qpos and dof differ for free and ball joints.
int JointValueCount(int joint_type, bool velocity)
{
	switch (joint_type) {
		case mjJNT_FREE:
			return velocity ? 6 : 7;
		case mjJNT_BALL:
			return velocity ? 3 : 4;
		default:
			return 1;
	}
}

void CheckJointValues(const mjModel &model, const std::map<std::string, std::vector<double>> &values, bool velocity)
{
	const char *kind = velocity ? "velocity" : "position";
	for (const auto &[name, axis_values] : values) {
		const int joint = mj_name2id(&model, mjOBJ_JOINT, name.c_str());
		if (joint < 0) {
			throw std::invalid_argument("initial joint " + std::string(kind) + ": unknown joint '" + name + "'");
		}
		const int expected = JointValueCount(model.jnt_type[joint], velocity);
		if (static_cast<int>(axis_values.size()) != expected) {
			throw std::invalid_argument("initial joint " + std::string(kind) + " for '" + name + "' needs exactly " +
			                            std::to_string(expected) + " values, got " + std::to_string(axis_values.size()));
		}
		for (const double value : axis_values) {
			if (!std::isfinite(value)) {
				throw std::invalid_argument("initial joint " + std::string(kind) + " for '" + name +
				                            "' has a non-finite value");
			}
		}
	}
}

} // namespace

void MiddlewareCore::LoadInitialJointStates(const InitialJointStates &states)
{
	auto &backend = Backend();
	RequireOffPhysicsThread(backend, "Loading initial joint states");
	backend.ControlReadModel([&](const mjModel &model, const mjData &) {
		CheckJointValues(model, states.positions, false);
		CheckJointValues(model, states.velocities, true);
	});
	backend.ControlApplyDataEdits([&](mjModel *model, mjData *data) {
		// The model may have been replaced between the check and the write; fail loud instead of indexing blindly.
		CheckJointValues(*model, states.positions, false);
		CheckJointValues(*model, states.velocities, true);
		for (const auto &[name, axis_values] : states.positions) {
			const int joint = mj_name2id(model, mjOBJ_JOINT, name.c_str());
			for (std::size_t axis = 0; axis < axis_values.size(); ++axis) {
				data->qpos[model->jnt_qposadr[joint] + axis]        = axis_values[axis];
				data->qvel[model->jnt_dofadr[joint] + axis]         = 0.0;
				data->qfrc_applied[model->jnt_dofadr[joint] + axis] = 0.0;
			}
		}
		for (const auto &[name, axis_values] : states.velocities) {
			const int joint = mj_name2id(model, mjOBJ_JOINT, name.c_str());
			for (std::size_t axis = 0; axis < axis_values.size(); ++axis) {
				data->qvel[model->jnt_dofadr[joint] + axis]         = axis_values[axis];
				data->qfrc_applied[model->jnt_dofadr[joint] + axis] = 0.0;
			}
		}
		mj_forward(model, data);
	});
}

} // namespace mujoco_nexus::middleware
