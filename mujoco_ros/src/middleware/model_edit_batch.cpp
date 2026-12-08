#include <mujoco_ros/model_edit_batch.hpp>

#include <cmath>
#include <stdexcept>

namespace mujoco_ros {

std::optional<DofSpan> FindJointDofSpan(const mjModel &model, const std::string &joint)
{
	const int jnt = mj_name2id(&model, mjOBJ_JOINT, joint.c_str());
	if (jnt < 0) {
		return std::nullopt;
	}
	const int count = model.jnt_type[jnt] == mjJNT_FREE ? 6 : model.jnt_type[jnt] == mjJNT_BALL ? 3 : 1;
	return DofSpan{ model.jnt_dofadr[jnt], count };
}

bool IsValidDofValue(double value)
{
	return std::isfinite(value) && value >= 0.0;
}

void WriteDofSpan(mjModel &model, ModelEditField field, DofSpan span, double value)
{
	mjtNum *dst = nullptr;
	switch (field) {
		case ModelEditField::kDofArmature:
			dst = model.dof_armature;
			break;
		case ModelEditField::kDofDamping:
			dst = model.dof_damping;
			break;
		case ModelEditField::kDofFrictionloss:
			dst = model.dof_frictionloss;
			break;
		default:
			throw std::logic_error("WriteDofSpan: not a DOF scalar field");
	}
	for (int i = 0; i < span.count; ++i) {
		dst[span.adr + i] = value;
	}
}

} // namespace mujoco_ros
