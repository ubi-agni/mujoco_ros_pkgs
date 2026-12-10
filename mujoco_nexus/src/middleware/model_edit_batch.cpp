#include <mujoco_nexus/model_edit_batch.hpp>

#include <cmath>
#include <stdexcept>

namespace mujoco_nexus {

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

namespace {

mjtNum *DofFieldArray(mjModel &model, ModelEditField field)
{
	switch (field) {
		case ModelEditField::kDofArmature:
			return model.dof_armature;
		case ModelEditField::kDofDamping:
			return model.dof_damping;
		case ModelEditField::kDofFrictionloss:
			return model.dof_frictionloss;
		default:
			throw std::logic_error("not a DOF scalar field");
	}
}

} // namespace

void WriteDofSpan(mjModel &model, ModelEditField field, DofSpan span, double value)
{
	mjtNum *dst = DofFieldArray(model, field);
	for (int i = 0; i < span.count; ++i) {
		dst[span.adr + i] = value;
	}
}

std::vector<double> ReadDofSpan(const mjModel &model, ModelEditField field, DofSpan span)
{
	// DofFieldArray only reads here; the const is dropped to reuse its field switch.
	const mjtNum *src = DofFieldArray(const_cast<mjModel &>(model), field);
	return std::vector<double>(src + span.adr, src + span.adr + span.count);
}

void RestoreDofSpan(mjModel &model, ModelEditField field, DofSpan span, const std::vector<double> &values)
{
	if (static_cast<int>(values.size()) != span.count) {
		throw std::logic_error("RestoreDofSpan: value count does not match the DOF span");
	}
	mjtNum *dst = DofFieldArray(model, field);
	for (int i = 0; i < span.count; ++i) {
		dst[span.adr + i] = values[static_cast<std::size_t>(i)];
	}
}

} // namespace mujoco_nexus
