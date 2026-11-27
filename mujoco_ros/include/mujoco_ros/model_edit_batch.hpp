#pragma once

#include <cstddef>
#include <cstdint>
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

/// Applied atomically: either every edit lands or none does.
struct ModelEditBatch
{
	std::vector<JointDofEdit> joint_edits;
	std::vector<ActuatorEdit> actuator_edits;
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
