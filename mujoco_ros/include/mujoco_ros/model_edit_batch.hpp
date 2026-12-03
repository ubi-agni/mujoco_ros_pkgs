#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace mujoco_ros {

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

} // namespace mujoco_ros
