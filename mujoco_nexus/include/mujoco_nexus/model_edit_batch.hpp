#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include <mujoco/mujoco.h>

namespace mujoco_nexus {

/// Compiled-model fields a plugin may edit at runtime, keyed by entity name (never by index: ids shift on recompile).
enum class ModelEditField
{
	kDofArmature,
	kDofDamping,
	kDofFrictionloss,
	kActuatorGaintype,
	kActuatorGainprm,
	kActuatorBiastype,
	kActuatorBiasprm,
	kActuatorCtrllimited,
};

enum class ModelEditEntityKind
{
	kJoint,
	kActuator,
	kBody,
	kGeom,
};

/// Every field belongs to exactly one entity kind.
constexpr ModelEditEntityKind EntityKindOf(ModelEditField field)
{
	return field <= ModelEditField::kDofFrictionloss ? ModelEditEntityKind::kJoint : ModelEditEntityKind::kActuator;
}

/// First DOF address and DOF count of one joint (hinge/slide 1, ball 3, free 6).
struct DofSpan
{
	int adr   = 0;
	int count = 0;
};

/// nullopt for a name that is not a joint of `model`.
std::optional<DofSpan> FindJointDofSpan(const mjModel &model, const std::string &joint);
/// DOF scalars are non-negative and finite.
bool IsValidDofValue(double value);
/// Broadcasts `value` to every DOF of `span`. `field` must be a DOF scalar field; the caller validated `value`.
void WriteDofSpan(mjModel &model, ModelEditField field, DofSpan span, double value);
/// Current per-DOF values of `span` (not a broadcast scalar: a compiled joint can carry different ones).
std::vector<double> ReadDofSpan(const mjModel &model, ModelEditField field, DofSpan span);
/// Puts back what ReadDofSpan returned; `values.size()` must be `span.count`.
void RestoreDofSpan(mjModel &model, ModelEditField field, DofSpan span, const std::vector<double> &values);

/// Writes `value` to every DOF of the named joint.
struct JointDofEdit
{
	std::string joint;
	ModelEditField field = ModelEditField::kDofArmature;
	double value         = 0.0;
};

/// `values` holds one number for the scalar/type fields; for gainprm/biasprm it holds the leading parameters
/// (1..mjNGAIN / 1..mjNBIAS), the remaining ones stay untouched.
struct ActuatorEdit
{
	std::string actuator;
	ModelEditField field = ModelEditField::kActuatorGainprm;
	std::vector<double> values;
};

/// Only the present fields are written; at least one must be present. `com`/`inertia_quat` (the inertial frame) are
/// refused for bodies MuJoCo compiled as simple, since mj_setConst aborts the process when that frame changes.
struct BodyInertialEdit
{
	std::string body;
	std::optional<double> mass;
	std::optional<std::array<double, 3>> com; ///< body_ipos
	std::optional<std::array<double, 3>> inertia; ///< principal inertia (body_inertia)
	std::optional<std::array<double, 4>> inertia_quat; ///< body_iquat; normalized on write
};

struct GeomFrictionEdit
{
	std::string geom;
	std::optional<std::array<double, 3>> friction; ///< slide, spin, roll
};

/// One body request in Studio RosAPI terms: a field is a requested change when present. The request is refused whole,
/// before anything is applied, when any requested change cannot be applied.
/// `body` names a body, else a geom whose parent body is meant.
struct BodyStateEdit
{
	std::string body;
	std::optional<std::array<double, 7>> pose; ///< free-joint qpos: x y z, quaternion w x y z
	std::optional<std::array<double, 6>> twist; ///< free-joint qvel
	std::optional<double> mass;
	/// Sets the free joint's qpos to qpos0, and its qvel to zero unless `twist` is set. Wins over `pose`.
	bool reset_qpos = false;
};

/// A body with exactly one joint that is free reports its joint's qpos/qvel; any other body its Cartesian
/// xpos/xquat and cvel.
struct BodyState
{
	std::string name; ///< the resolved body, also when the request named one of its geoms
	std::array<double, 7> pose{};
	std::array<double, 6> twist{};
	double mass = 0.0;
};

struct GeomPropertiesEdit
{
	std::string geom;
	std::optional<double> body_mass; ///< mass of the body the geom belongs to
	std::optional<std::array<double, 3>> friction; ///< slide, spin, roll
	std::optional<int> type; ///< mjtGeom; applied through the spec
	std::optional<std::array<double, 3>> size; ///< applied through the spec
};

struct GeomProperties
{
	double body_mass = 0.0;
	std::array<double, 3> friction{};
	std::array<double, 3> size{};
	int type = 0; ///< mjtGeom
};

/// One equality constraint request in Studio RosAPI terms: a field is a requested change when present. `type` is the
/// constraint type the client believes it edits (mjtEq); a mismatch with the model is refused, never reinterpreted.
/// Fields the type has no use for (anchor on a joint, polycoef on a weld, ...) are refused too.
struct EqConstraintEdit
{
	std::string name;
	int type = 0;
	std::optional<bool> active;
	std::optional<std::array<double, 7>> solver_params; ///< solimp (5) then solref (2)
	std::optional<std::string> element1; ///< body/site, joint or tendon by the constraint's type
	std::optional<std::string> element2;
	std::optional<double> torquescale; ///< weld
	std::optional<std::array<double, 3>> anchor; ///< weld, connect
	std::optional<std::array<double, 7>> relpose; ///< weld: x y z, quaternion w x y z
	std::optional<std::array<double, 5>> polycoef; ///< joint, tendon
};

/// Fields the constraint's type does not use stay zero or empty.
struct EqConstraint
{
	int type    = 0;
	bool active = false;
	std::array<double, 7> solver_params{};
	std::string element1;
	std::string element2;
	double torquescale = 0.0;
	std::array<double, 3> anchor{};
	std::array<double, 7> relpose{};
	std::array<double, 5> polycoef{};
};

/// Initial joint values by joint name, as the `initial_joint_states` / `initial_joint_velocities` params carry them.
/// Position counts: free 7 (x y z, quaternion w x y z), ball 4 (quaternion), slide/hinge 1. Velocity counts:
/// free 6, ball 3, slide/hinge 1.
struct InitialJointStates
{
	std::map<std::string, std::vector<double>> positions;
	std::map<std::string, std::vector<double>> velocities;
};

/// Applied atomically: either every edit lands or none does.
struct ModelEditBatch
{
	std::vector<JointDofEdit> joint_edits;
	std::vector<ActuatorEdit> actuator_edits;
	std::vector<BodyInertialEdit> body_edits;
	std::vector<GeomFrictionEdit> geom_edits;
};

using ModelEditBatchId = std::uint64_t;

struct ModelEditBatchResult
{
	bool ok = false;
	/// Names the offending entity/field on failure; empty on success.
	std::string reason;
	std::size_t edit_count = 0;
};

/// A batch ApplyPendingModelEdits completed (applied or rejected), for the caller to log.
struct CompletedModelEditBatch
{
	ModelEditBatchId id = 0;
	ModelEditBatchResult result;
};

} // namespace mujoco_nexus
