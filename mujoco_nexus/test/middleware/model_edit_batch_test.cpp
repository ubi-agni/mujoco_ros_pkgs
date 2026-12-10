#include <gtest/gtest.h>

#include <mujoco_nexus/middleware/middleware_core.hpp>
#include <mujoco_nexus/model_edit_batch.hpp>
#include <mujoco_nexus/plugin_adapter.hpp>

#include "middleware_fakes.hpp"

#include <mujoco/mujoco.h>

#include <array>
#include <cmath>
#include <stdexcept>
#include <optional>
#include <limits>
#include <memory>
#include <string>
#include <thread>

namespace mujoco_nexus::middleware {
namespace {

using namespace test_support;

constexpr const char *kXml = R"(
<mujoco>
  <worldbody>
    <body name="link">
      <joint name="arm_joint" type="hinge" axis="0 0 1" armature="0.1" damping="0.2" frictionloss="0.3"/>
      <geom name="link_geom" size="0.1" mass="1" friction="0.5 0.01 0.002"/>
    </body>
    <body name="welded" pos="1 0 0">
      <geom size="0.1" mass="1"/>
    </body>
    <body name="free_frame" pos="2 0 0" simple="false">
      <joint type="slide" axis="1 0 0"/>
      <geom size="0.1" mass="1"/>
    </body>
  </worldbody>
  <actuator>
    <general name="drive" joint="arm_joint" gainprm="1" biasprm="0 0 0" ctrllimited="false" ctrlrange="-1 1"/>
    <general name="unranged" joint="arm_joint" gainprm="1" biasprm="0 0 0"/>
  </actuator>
</mujoco>)";

struct ModelDeleter
{
	void operator()(mjModel *m) const { mj_deleteModel(m); }
};

struct DataDeleter
{
	void operator()(mjData *d) const { mj_deleteData(d); }
};

class ModelEditCore : public ::testing::Test
{
protected:
	void SetUp() override
	{
		char err[512] = "";
		mjSpec *spec  = mj_parseXMLString(kXml, nullptr, err, sizeof(err));
		ASSERT_NE(spec, nullptr) << err;
		model_.reset(mj_compile(spec, nullptr));
		mj_deleteSpec(spec);
		ASSERT_NE(model_, nullptr);
		data_.reset(mj_makeData(model_.get()));
		ASSERT_NE(data_, nullptr);
		joint_dof_ = model_->jnt_dofadr[mj_name2id(model_.get(), mjOBJ_JOINT, "arm_joint")];
	}

	static ModelEditBatch ArmatureBatch(double value)
	{
		ModelEditBatch batch;
		batch.joint_edits.push_back({ "arm_joint", ModelEditField::kDofArmature, value });
		return batch;
	}

	FakeControlBackend backend_;
	MiddlewareCore core_{ backend_ };
	std::unique_ptr<mjModel, ModelDeleter> model_;
	std::unique_ptr<mjData, DataDeleter> data_;
	int joint_dof_ = -1;
};

TEST_F(ModelEditCore, SubmitStaysPendingUntilApplied)
{
	const auto id = core_.SubmitModelEditBatch(ArmatureBatch(0.5));
	EXPECT_FALSE(core_.PollModelEditBatch(id).has_value());
	EXPECT_DOUBLE_EQ(model_->dof_armature[joint_dof_], 0.1);

	core_.ApplyPendingModelEdits(*model_, *data_);

	const auto result = core_.PollModelEditBatch(id);
	ASSERT_TRUE(result.has_value());
	EXPECT_TRUE(result->ok) << result->reason;
	EXPECT_EQ(result->edit_count, 1u);
	EXPECT_DOUBLE_EQ(model_->dof_armature[joint_dof_], 0.5);
	EXPECT_THROW(core_.PollModelEditBatch(id), std::invalid_argument);
}

TEST_F(ModelEditCore, UnknownJointRejectsWholeBatchWithoutWriting)
{
	ModelEditBatch batch = ArmatureBatch(0.5);
	batch.joint_edits.push_back({ "no_such_joint", ModelEditField::kDofDamping, 1.0 });
	const auto id = core_.SubmitModelEditBatch(batch);

	core_.ApplyPendingModelEdits(*model_, *data_);

	const auto result = core_.PollModelEditBatch(id);
	ASSERT_TRUE(result.has_value());
	EXPECT_FALSE(result->ok);
	EXPECT_NE(result->reason.find("no_such_joint"), std::string::npos) << result->reason;
	EXPECT_DOUBLE_EQ(model_->dof_armature[joint_dof_], 0.1);
	EXPECT_DOUBLE_EQ(model_->dof_damping[joint_dof_], 0.2);
}

TEST_F(ModelEditCore, OverlappingPendingFieldRejectsLaterBatchWhole)
{
	const auto first = core_.SubmitModelEditBatch(ArmatureBatch(0.5));

	ModelEditBatch second = ArmatureBatch(0.7);
	second.joint_edits.push_back({ "arm_joint", ModelEditField::kDofDamping, 9.0 });
	const auto second_id = core_.SubmitModelEditBatch(second);

	const auto rejected = core_.PollModelEditBatch(second_id);
	ASSERT_TRUE(rejected.has_value());
	EXPECT_FALSE(rejected->ok);
	EXPECT_NE(rejected->reason.find("arm_joint"), std::string::npos) << rejected->reason;

	core_.ApplyPendingModelEdits(*model_, *data_);
	EXPECT_TRUE(core_.PollModelEditBatch(first)->ok);
	EXPECT_DOUBLE_EQ(model_->dof_armature[joint_dof_], 0.5);
	EXPECT_DOUBLE_EQ(model_->dof_damping[joint_dof_], 0.2); // rejected batch left no partial write

	// Once applied, the field is free again.
	const auto third = core_.SubmitModelEditBatch(ArmatureBatch(0.9));
	core_.ApplyPendingModelEdits(*model_, *data_);
	EXPECT_TRUE(core_.PollModelEditBatch(third)->ok);
	EXPECT_DOUBLE_EQ(model_->dof_armature[joint_dof_], 0.9);
}

TEST_F(ModelEditCore, InvalidValuesRejectBatch)
{
	for (double bad : { -1.0, std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity() }) {
		const auto id = core_.SubmitModelEditBatch(ArmatureBatch(bad));
		core_.ApplyPendingModelEdits(*model_, *data_);
		const auto result = core_.PollModelEditBatch(id);
		ASSERT_TRUE(result.has_value());
		EXPECT_FALSE(result->ok) << bad;
		EXPECT_DOUBLE_EQ(model_->dof_armature[joint_dof_], 0.1);
	}
}

TEST_F(ModelEditCore, ActuatorEditsApplyAndValidate)
{
	const int act = mj_name2id(model_.get(), mjOBJ_ACTUATOR, "drive");
	ModelEditBatch batch;
	batch.actuator_edits.push_back({ "drive", ModelEditField::kActuatorGainprm, { 4.0, 5.0 } });
	batch.actuator_edits.push_back({ "drive", ModelEditField::kActuatorBiastype, { double(mjBIAS_AFFINE) } });
	batch.actuator_edits.push_back({ "drive", ModelEditField::kActuatorCtrllimited, { 1.0 } });
	const auto id = core_.SubmitModelEditBatch(batch);
	core_.ApplyPendingModelEdits(*model_, *data_);
	ASSERT_TRUE(core_.PollModelEditBatch(id)->ok);
	EXPECT_DOUBLE_EQ(model_->actuator_gainprm[act * mjNGAIN], 4.0);
	EXPECT_DOUBLE_EQ(model_->actuator_gainprm[act * mjNGAIN + 1], 5.0);
	EXPECT_EQ(model_->actuator_biastype[act], mjBIAS_AFFINE);
	EXPECT_EQ(model_->actuator_ctrllimited[act], 1);

	ModelEditBatch bad;
	bad.actuator_edits.push_back({ "drive", ModelEditField::kActuatorBiastype, { 99.0 } });
	const auto bad_id = core_.SubmitModelEditBatch(bad);
	core_.ApplyPendingModelEdits(*model_, *data_);
	EXPECT_FALSE(core_.PollModelEditBatch(bad_id)->ok);
	EXPECT_EQ(model_->actuator_biastype[act], mjBIAS_AFFINE);
}

TEST_F(ModelEditCore, ActuatorTypeAndLimitRowsFailClosed)
{
	struct Row
	{
		const char *actuator;
		ModelEditField field;
		double value;
		const char *reason_part;
	};
	const Row rows[] = {
		{ "drive", ModelEditField::kActuatorGaintype, double(mjGAIN_PID), "gaintype" },
		{ "drive", ModelEditField::kActuatorGaintype, double(mjGAIN_USER), "gaintype" },
		{ "drive", ModelEditField::kActuatorBiastype, double(mjBIAS_DCMOTOR), "biastype" },
		{ "drive", ModelEditField::kActuatorBiastype, double(mjBIAS_USER), "biastype" },
		{ "unranged", ModelEditField::kActuatorCtrllimited, 1.0, "ctrlrange" },
	};
	for (const auto &row : rows) {
		const int act       = mj_name2id(model_.get(), mjOBJ_ACTUATOR, row.actuator);
		const int gain      = model_->actuator_gaintype[act];
		const int bias      = model_->actuator_biastype[act];
		const mjtByte limit = model_->actuator_ctrllimited[act];
		ModelEditBatch batch;
		batch.actuator_edits.push_back({ row.actuator, row.field, { row.value } });
		const auto id = core_.SubmitModelEditBatch(batch);
		core_.ApplyPendingModelEdits(*model_, *data_);
		const auto result = core_.PollModelEditBatch(id);
		ASSERT_TRUE(result.has_value());
		EXPECT_FALSE(result->ok) << row.reason_part << " " << row.value;
		EXPECT_NE(result->reason.find(row.actuator), std::string::npos) << result->reason;
		EXPECT_NE(result->reason.find(row.reason_part), std::string::npos) << result->reason;
		EXPECT_EQ(model_->actuator_gaintype[act], gain);
		EXPECT_EQ(model_->actuator_biastype[act], bias);
		EXPECT_EQ(model_->actuator_ctrllimited[act], limit);
	}
}

TEST_F(ModelEditCore, ApplyKeepsLiveQpos)
{
	data_->qpos[0] = 0.7;
	const auto id  = core_.SubmitModelEditBatch(ArmatureBatch(0.5));
	core_.ApplyPendingModelEdits(*model_, *data_);
	ASSERT_TRUE(core_.PollModelEditBatch(id)->ok);
	EXPECT_DOUBLE_EQ(data_->qpos[0], 0.7);
}

TEST_F(ModelEditCore, ApplyRefreshesDerivedConstants)
{
	// dof_invweight0 is derived from armature by mj_setConst; a raw write alone would leave it stale.
	const mjtNum before = model_->dof_invweight0[joint_dof_];
	const auto id       = core_.SubmitModelEditBatch(ArmatureBatch(5.0));
	core_.ApplyPendingModelEdits(*model_, *data_);
	ASSERT_TRUE(core_.PollModelEditBatch(id)->ok);
	EXPECT_LT(model_->dof_invweight0[joint_dof_], before);
}

TEST_F(ModelEditCore, BodyMassOnlyEditAppliesAndLeavesInertia)
{
	const int b = mj_name2id(model_.get(), mjOBJ_BODY, "free_frame");
	const std::array<double, 3> inertia{ model_->body_inertia[3 * b], model_->body_inertia[3 * b + 1],
		                                  model_->body_inertia[3 * b + 2] };
	const std::array<double, 3> ipos{ model_->body_ipos[3 * b], model_->body_ipos[3 * b + 1],
		                               model_->body_ipos[3 * b + 2] };
	ModelEditBatch batch;
	batch.body_edits.push_back({ "free_frame", 7.25, std::nullopt, std::nullopt, std::nullopt });
	const auto id = core_.SubmitModelEditBatch(batch);
	core_.ApplyPendingModelEdits(*model_, *data_);
	const auto result = core_.PollModelEditBatch(id);
	ASSERT_TRUE(result.has_value());
	EXPECT_TRUE(result->ok) << result->reason;
	EXPECT_EQ(result->edit_count, 1u);
	EXPECT_DOUBLE_EQ(model_->body_mass[b], 7.25);
	for (int i = 0; i < 3; ++i) {
		EXPECT_DOUBLE_EQ(model_->body_inertia[3 * b + i], inertia[i]);
		EXPECT_DOUBLE_EQ(model_->body_ipos[3 * b + i], ipos[i]);
	}
}

TEST_F(ModelEditCore, BodyFullInertialEditApplies)
{
	const int b = mj_name2id(model_.get(), mjOBJ_BODY, "free_frame");
	ModelEditBatch batch;
	batch.body_edits.push_back({ "free_frame", 3.0, std::array<double, 3>{ 0.01, 0.02, 0.03 },
	                             std::array<double, 3>{ 0.1, 0.2, 0.3 }, std::array<double, 4>{ 0.0, 0.0, 2.0, 0.0 } });
	const auto id = core_.SubmitModelEditBatch(batch);
	core_.ApplyPendingModelEdits(*model_, *data_);
	const auto result = core_.PollModelEditBatch(id);
	ASSERT_TRUE(result.has_value());
	EXPECT_TRUE(result->ok) << result->reason;
	EXPECT_DOUBLE_EQ(model_->body_mass[b], 3.0);
	const double ipos[3]    = { 0.01, 0.02, 0.03 };
	const double inertia[3] = { 0.1, 0.2, 0.3 };
	const double iquat[4]   = { 0.0, 0.0, 1.0, 0.0 };
	for (int i = 0; i < 3; ++i) {
		EXPECT_DOUBLE_EQ(model_->body_ipos[3 * b + i], ipos[i]);
		EXPECT_DOUBLE_EQ(model_->body_inertia[3 * b + i], inertia[i]);
	}
	for (int i = 0; i < 4; ++i) {
		EXPECT_DOUBLE_EQ(model_->body_iquat[4 * b + i], iquat[i]);
	}
}

TEST_F(ModelEditCore, BodySimpleWithIposRejectsWholeBatch)
{
	const int b = mj_name2id(model_.get(), mjOBJ_BODY, "welded");
	ASSERT_NE(model_->body_simple[b], 0) << "fixture body must be compiled as simple";
	const double mass_before = model_->body_mass[b];

	ModelEditBatch batch = ArmatureBatch(0.5);
	batch.body_edits.push_back({ "welded", 2.0, std::array<double, 3>{ 0.01, 0.0, 0.0 }, std::nullopt, std::nullopt });
	const auto id = core_.SubmitModelEditBatch(batch);
	core_.ApplyPendingModelEdits(*model_, *data_);
	const auto result = core_.PollModelEditBatch(id);
	ASSERT_TRUE(result.has_value());
	EXPECT_FALSE(result->ok);
	EXPECT_NE(result->reason.find("welded"), std::string::npos) << result->reason;
	EXPECT_DOUBLE_EQ(model_->dof_armature[joint_dof_], 0.1);
	EXPECT_DOUBLE_EQ(model_->body_mass[b], mass_before);

	// Mass-only stays valid on a simple body.
	ModelEditBatch mass_only;
	mass_only.body_edits.push_back({ "welded", 2.0, std::nullopt, std::nullopt, std::nullopt });
	const auto ok_id = core_.SubmitModelEditBatch(mass_only);
	core_.ApplyPendingModelEdits(*model_, *data_);
	EXPECT_TRUE(core_.PollModelEditBatch(ok_id)->ok);
	EXPECT_DOUBLE_EQ(model_->body_mass[b], 2.0);
}

TEST_F(ModelEditCore, UnknownBodyRejectsWholeBatch)
{
	ModelEditBatch batch = ArmatureBatch(0.5);
	batch.body_edits.push_back({ "no_such_body", 2.0, std::nullopt, std::nullopt, std::nullopt });
	const auto id = core_.SubmitModelEditBatch(batch);
	core_.ApplyPendingModelEdits(*model_, *data_);
	const auto result = core_.PollModelEditBatch(id);
	ASSERT_TRUE(result.has_value());
	EXPECT_FALSE(result->ok);
	EXPECT_NE(result->reason.find("no_such_body"), std::string::npos) << result->reason;
	EXPECT_DOUBLE_EQ(model_->dof_armature[joint_dof_], 0.1);
}

TEST_F(ModelEditCore, GeomFrictionEditApplies)
{
	const int g = mj_name2id(model_.get(), mjOBJ_GEOM, "link_geom");
	ModelEditBatch batch;
	batch.geom_edits.push_back({ "link_geom", std::array<double, 3>{ 0.9, 0.03, 0.004 } });
	const auto id = core_.SubmitModelEditBatch(batch);
	core_.ApplyPendingModelEdits(*model_, *data_);
	const auto result = core_.PollModelEditBatch(id);
	ASSERT_TRUE(result.has_value());
	EXPECT_TRUE(result->ok) << result->reason;
	EXPECT_EQ(result->edit_count, 1u);
	EXPECT_DOUBLE_EQ(model_->geom_friction[3 * g], 0.9);
	EXPECT_DOUBLE_EQ(model_->geom_friction[3 * g + 1], 0.03);
	EXPECT_DOUBLE_EQ(model_->geom_friction[3 * g + 2], 0.004);
}

TEST_F(ModelEditCore, UnknownGeomRejectsWholeBatch)
{
	ModelEditBatch batch = ArmatureBatch(0.5);
	batch.geom_edits.push_back({ "no_such_geom", std::array<double, 3>{ 0.9, 0.03, 0.004 } });
	const auto id = core_.SubmitModelEditBatch(batch);
	core_.ApplyPendingModelEdits(*model_, *data_);
	const auto result = core_.PollModelEditBatch(id);
	ASSERT_TRUE(result.has_value());
	EXPECT_FALSE(result->ok);
	EXPECT_NE(result->reason.find("no_such_geom"), std::string::npos) << result->reason;
	EXPECT_DOUBLE_EQ(model_->dof_armature[joint_dof_], 0.1);
}

TEST_F(ModelEditCore, InvalidBodyAndGeomValuesRejectWholeBatch)
{
	const int b      = mj_name2id(model_.get(), mjOBJ_BODY, "free_frame");
	const double nan = std::numeric_limits<double>::quiet_NaN();
	for (double bad_mass : { 0.0, -1.0, nan, std::numeric_limits<double>::infinity() }) {
		ModelEditBatch batch = ArmatureBatch(0.5);
		batch.body_edits.push_back({ "free_frame", bad_mass, std::nullopt, std::nullopt, std::nullopt });
		const auto id = core_.SubmitModelEditBatch(batch);
		core_.ApplyPendingModelEdits(*model_, *data_);
		const auto result = core_.PollModelEditBatch(id);
		ASSERT_TRUE(result.has_value());
		EXPECT_FALSE(result->ok) << bad_mass;
		EXPECT_DOUBLE_EQ(model_->dof_armature[joint_dof_], 0.1);
		EXPECT_DOUBLE_EQ(model_->body_mass[b], 1.0);
	}
	const double inertia_before[3] = { model_->body_inertia[3 * b], model_->body_inertia[3 * b + 1],
		                                model_->body_inertia[3 * b + 2] };
	const double com_before[3]     = { model_->body_ipos[3 * b], model_->body_ipos[3 * b + 1],
		                                model_->body_ipos[3 * b + 2] };
	const double iquat_before[4]   = { model_->body_iquat[4 * b], model_->body_iquat[4 * b + 1],
		                                model_->body_iquat[4 * b + 2], model_->body_iquat[4 * b + 3] };
	using Vec3                     = std::array<double, 3>;
	using Quat                     = std::array<double, 4>;
	struct BadBody
	{
		std::optional<Vec3> com;
		std::optional<Vec3> inertia;
		std::optional<Quat> iquat;
		const char *reason;
	};
	const BadBody bad_bodies[] = {
		{ Vec3{ nan, 0.0, 0.0 }, std::nullopt, std::nullopt, "com" },
		{ std::nullopt, Vec3{ 0.1, 0.0, 0.1 }, std::nullopt, "inertia" },
		{ std::nullopt, Vec3{ 0.1, -0.1, 0.1 }, std::nullopt, "inertia" },
		{ std::nullopt, Vec3{ 0.1, nan, 0.1 }, std::nullopt, "inertia" },
		// Triangle inequality, each of the three orderings.
		{ std::nullopt, Vec3{ 0.01, 0.01, 1.0 }, std::nullopt, "A + B >= C" },
		{ std::nullopt, Vec3{ 0.01, 1.0, 0.01 }, std::nullopt, "A + B >= C" },
		{ std::nullopt, Vec3{ 1.0, 0.01, 0.01 }, std::nullopt, "A + B >= C" },
		{ std::nullopt, std::nullopt, Quat{ 0.0, 0.0, 0.0, 0.0 }, "quaternion" },
		{ std::nullopt, std::nullopt, Quat{ nan, 0.0, 0.0, 1.0 }, "quaternion" },
	};
	for (const auto &bad : bad_bodies) {
		ModelEditBatch batch = ArmatureBatch(0.5);
		batch.body_edits.push_back({ "free_frame", 2.0, bad.com, bad.inertia, bad.iquat });
		const auto id = core_.SubmitModelEditBatch(batch);
		core_.ApplyPendingModelEdits(*model_, *data_);
		const auto result = core_.PollModelEditBatch(id);
		ASSERT_TRUE(result.has_value());
		EXPECT_FALSE(result->ok) << bad.reason;
		EXPECT_NE(result->reason.find(bad.reason), std::string::npos) << result->reason;
		EXPECT_DOUBLE_EQ(model_->dof_armature[joint_dof_], 0.1);
		EXPECT_DOUBLE_EQ(model_->body_mass[b], 1.0);
		for (int i = 0; i < 3; ++i) {
			EXPECT_DOUBLE_EQ(model_->body_inertia[3 * b + i], inertia_before[i]);
			EXPECT_DOUBLE_EQ(model_->body_ipos[3 * b + i], com_before[i]);
		}
		for (int i = 0; i < 4; ++i) {
			EXPECT_DOUBLE_EQ(model_->body_iquat[4 * b + i], iquat_before[i]);
		}
	}
	const int g = mj_name2id(model_.get(), mjOBJ_GEOM, "link_geom");
	for (const auto &bad : { std::array<double, 3>{ -0.1, 0.0, 0.0 }, std::array<double, 3>{ nan, 0.0, 0.0 } }) {
		ModelEditBatch batch;
		batch.geom_edits.push_back({ "link_geom", bad });
		const auto id = core_.SubmitModelEditBatch(batch);
		core_.ApplyPendingModelEdits(*model_, *data_);
		EXPECT_FALSE(core_.PollModelEditBatch(id)->ok);
		EXPECT_DOUBLE_EQ(model_->geom_friction[3 * g], 0.5);
	}
}

TEST_F(ModelEditCore, EmptyBodyEditRejectsWholeBatch)
{
	const int b          = mj_name2id(model_.get(), mjOBJ_BODY, "free_frame");
	ModelEditBatch batch = ArmatureBatch(0.5);
	batch.body_edits.push_back({ "free_frame", std::nullopt, std::nullopt, std::nullopt, std::nullopt });
	const auto id = core_.SubmitModelEditBatch(batch);
	core_.ApplyPendingModelEdits(*model_, *data_);
	const auto result = core_.PollModelEditBatch(id);
	ASSERT_TRUE(result.has_value());
	EXPECT_FALSE(result->ok);
	EXPECT_NE(result->reason.find("free_frame"), std::string::npos) << result->reason;
	EXPECT_DOUBLE_EQ(model_->dof_armature[joint_dof_], 0.1);
	EXPECT_DOUBLE_EQ(model_->body_mass[b], 1.0);
}

TEST_F(ModelEditCore, OverlappingBodyAndGeomFieldsRejectLaterBatch)
{
	ModelEditBatch first;
	first.body_edits.push_back({ "free_frame", 2.0, std::nullopt, std::nullopt, std::nullopt });
	first.geom_edits.push_back({ "link_geom", std::array<double, 3>{ 0.9, 0.0, 0.0 } });
	const auto first_id = core_.SubmitModelEditBatch(first);

	ModelEditBatch same_mass;
	same_mass.body_edits.push_back({ "free_frame", 3.0, std::nullopt, std::nullopt, std::nullopt });
	EXPECT_FALSE(core_.PollModelEditBatch(core_.SubmitModelEditBatch(same_mass))->ok);

	ModelEditBatch same_geom;
	same_geom.geom_edits.push_back({ "link_geom", std::array<double, 3>{ 0.8, 0.0, 0.0 } });
	EXPECT_FALSE(core_.PollModelEditBatch(core_.SubmitModelEditBatch(same_geom))->ok);

	// A different body field does not collide.
	ModelEditBatch other_field;
	other_field.body_edits.push_back(
	    { "free_frame", std::nullopt, std::nullopt, std::array<double, 3>{ 1, 1, 1 }, std::nullopt });
	const auto other_id = core_.SubmitModelEditBatch(other_field);
	EXPECT_FALSE(core_.PollModelEditBatch(other_id).has_value());

	core_.ApplyPendingModelEdits(*model_, *data_);
	EXPECT_TRUE(core_.PollModelEditBatch(first_id)->ok);
	EXPECT_TRUE(core_.PollModelEditBatch(other_id)->ok);
}

TEST_F(ModelEditCore, ClearFailsPendingBatches)
{
	const auto id = core_.SubmitModelEditBatch(ArmatureBatch(0.5));
	core_.ClearPendingModelEdits("model generation changed");
	const auto result = core_.PollModelEditBatch(id);
	ASSERT_TRUE(result.has_value());
	EXPECT_FALSE(result->ok);
	EXPECT_EQ(result->reason, "model generation changed");

	core_.ApplyPendingModelEdits(*model_, *data_);
	EXPECT_DOUBLE_EQ(model_->dof_armature[joint_dof_], 0.1);
}

constexpr ModelGeneration kGen{ 3 };

class ClaimedDofCore : public ModelEditCore
{
protected:
	DofParamHandle ClaimInLoad(const std::string &joint, ModelEditField field)
	{
		ScopedDofWriteWindow window(core_, *model_, kGen, DofWriteWindowKind::kLoad);
		return core_.ClaimDofParam(joint, field);
	}

	DofParamWriter writer_{ core_ };
};

TEST_F(ClaimedDofCore, ClaimUnknownJointThrows)
{
	ScopedDofWriteWindow window(core_, *model_, kGen, DofWriteWindowKind::kLoad);
	try {
		core_.ClaimDofParam("no_such_joint", ModelEditField::kDofDamping);
		FAIL() << "expected throw";
	} catch (const std::invalid_argument &e) {
		EXPECT_NE(std::string(e.what()).find("no_such_joint"), std::string::npos) << e.what();
	}
}

TEST_F(ClaimedDofCore, ClaimOnlyDampingAndFrictionlossFields)
{
	ScopedDofWriteWindow window(core_, *model_, kGen, DofWriteWindowKind::kLoad);
	EXPECT_THROW(core_.ClaimDofParam("arm_joint", ModelEditField::kDofArmature), std::invalid_argument);
	EXPECT_THROW(core_.ClaimDofParam("arm_joint", ModelEditField::kActuatorGainprm), std::invalid_argument);
	EXPECT_NO_THROW(core_.ClaimDofParam("arm_joint", ModelEditField::kDofDamping));
	EXPECT_NO_THROW(core_.ClaimDofParam("arm_joint", ModelEditField::kDofFrictionloss));
}

TEST_F(ClaimedDofCore, DuplicateClaimThrows)
{
	ScopedDofWriteWindow window(core_, *model_, kGen, DofWriteWindowKind::kLoad);
	core_.ClaimDofParam("arm_joint", ModelEditField::kDofDamping);
	try {
		core_.ClaimDofParam("arm_joint", ModelEditField::kDofDamping);
		FAIL() << "expected throw";
	} catch (const std::logic_error &e) {
		EXPECT_NE(std::string(e.what()).find("already claimed"), std::string::npos) << e.what();
	}
}

TEST_F(ClaimedDofCore, ClaimOutsideLoadWindowThrows)
{
	EXPECT_THROW(core_.ClaimDofParam("arm_joint", ModelEditField::kDofDamping), std::logic_error);
	ScopedDofWriteWindow window(core_, *model_, kGen, DofWriteWindowKind::kLastStage);
	EXPECT_THROW(core_.ClaimDofParam("arm_joint", ModelEditField::kDofDamping), std::logic_error);
}

TEST_F(ClaimedDofCore, ClaimedKeyRejectsBatchButNotOtherFields)
{
	ClaimInLoad("arm_joint", ModelEditField::kDofFrictionloss);

	ModelEditBatch claimed;
	claimed.joint_edits.push_back({ "arm_joint", ModelEditField::kDofFrictionloss, 0.5 });
	const auto rejected = core_.PollModelEditBatch(core_.SubmitModelEditBatch(claimed));
	ASSERT_TRUE(rejected.has_value());
	EXPECT_FALSE(rejected->ok);
	EXPECT_NE(rejected->reason.find("arm_joint"), std::string::npos) << rejected->reason;
	EXPECT_NE(rejected->reason.find("claimed"), std::string::npos) << rejected->reason;

	// A rejected batch is whole: the unclaimed edit next to the claimed one must not land either.
	ModelEditBatch mixed = ArmatureBatch(0.9);
	mixed.joint_edits.push_back({ "arm_joint", ModelEditField::kDofFrictionloss, 0.5 });
	EXPECT_FALSE(core_.PollModelEditBatch(core_.SubmitModelEditBatch(mixed))->ok);
	core_.ApplyPendingModelEdits(*model_, *data_);
	EXPECT_DOUBLE_EQ(model_->dof_armature[joint_dof_], 0.1);
	EXPECT_DOUBLE_EQ(model_->dof_frictionloss[joint_dof_], 0.3);

	// Same joint, other field: not claimed, still the batch path.
	const auto free_id = core_.SubmitModelEditBatch(ArmatureBatch(0.9));
	core_.ApplyPendingModelEdits(*model_, *data_);
	EXPECT_TRUE(core_.PollModelEditBatch(free_id)->ok);
	EXPECT_DOUBLE_EQ(model_->dof_armature[joint_dof_], 0.9);
}

TEST_F(ClaimedDofCore, PendingBatchBlocksClaim)
{
	ModelEditBatch batch;
	batch.joint_edits.push_back({ "arm_joint", ModelEditField::kDofDamping, 0.5 });
	const auto id = core_.SubmitModelEditBatch(batch);

	try {
		ClaimInLoad("arm_joint", ModelEditField::kDofDamping);
		FAIL() << "expected throw";
	} catch (const std::logic_error &e) {
		EXPECT_NE(std::string(e.what()).find("pending"), std::string::npos) << e.what();
	}
	// The pending batch is untouched and other keys stay claimable.
	EXPECT_NO_THROW(ClaimInLoad("arm_joint", ModelEditField::kDofFrictionloss));
	core_.ApplyPendingModelEdits(*model_, *data_);
	EXPECT_TRUE(core_.PollModelEditBatch(id)->ok);
	EXPECT_DOUBLE_EQ(model_->dof_damping[joint_dof_], 0.5);
}

TEST_F(ClaimedDofCore, AppliedBatchDoesNotBlockClaim)
{
	ModelEditBatch batch;
	batch.joint_edits.push_back({ "arm_joint", ModelEditField::kDofDamping, 0.5 });
	const auto id = core_.SubmitModelEditBatch(batch);
	core_.ApplyPendingModelEdits(*model_, *data_);
	ASSERT_TRUE(core_.PollModelEditBatch(id)->ok);
	EXPECT_NO_THROW(ClaimInLoad("arm_joint", ModelEditField::kDofDamping));
}

TEST_F(ClaimedDofCore, SetThrowsWhileWindowIsClosed)
{
	const auto handle = ClaimInLoad("arm_joint", ModelEditField::kDofDamping);
	try {
		writer_.set(handle, 1.0);
		FAIL() << "expected throw";
	} catch (const std::logic_error &e) {
		EXPECT_NE(std::string(e.what()).find("window"), std::string::npos) << e.what();
	}
}

TEST_F(ClaimedDofCore, SetIsAllowedInLoadAndLastStageWindows)
{
	DofParamHandle handle;
	{
		ScopedDofWriteWindow load(core_, *model_, kGen, DofWriteWindowKind::kLoad);
		handle = core_.ClaimDofParam("arm_joint", ModelEditField::kDofDamping);
		EXPECT_NO_THROW(writer_.set(handle, 1.0));
	}
	EXPECT_THROW(writer_.set(handle, 1.0), std::logic_error);
	{
		ScopedDofWriteWindow last(core_, *model_, kGen, DofWriteWindowKind::kLastStage);
		EXPECT_NO_THROW(writer_.set(handle, 2.0));
	}
	EXPECT_THROW(writer_.set(handle, 1.0), std::logic_error);
}

TEST_F(ClaimedDofCore, SetRejectsDefaultHandleAndForeignGeneration)
{
	const auto handle = ClaimInLoad("arm_joint", ModelEditField::kDofDamping);
	ScopedDofWriteWindow window(core_, *model_, ModelGeneration(kGen.value() + 1), DofWriteWindowKind::kLastStage);
	EXPECT_THROW(writer_.set(DofParamHandle{}, 1.0), std::logic_error);
	try {
		writer_.set(handle, 1.0);
		FAIL() << "expected throw";
	} catch (const std::logic_error &e) {
		EXPECT_NE(std::string(e.what()).find("generation"), std::string::npos) << e.what();
	}
}

TEST_F(ClaimedDofCore, SetAndClaimFromAnotherThreadThrow)
{
	ScopedDofWriteWindow window(core_, *model_, kGen, DofWriteWindowKind::kLoad);
	const auto handle = core_.ClaimDofParam("arm_joint", ModelEditField::kDofDamping);
	bool set_threw    = false;
	bool claim_threw  = false;
	std::thread worker([&] {
		try {
			writer_.set(handle, 1.0);
		} catch (const std::logic_error &) {
			set_threw = true;
		}
		try {
			core_.ClaimDofParam("arm_joint", ModelEditField::kDofFrictionloss);
		} catch (const std::logic_error &) {
			claim_threw = true;
		}
	});
	worker.join();
	EXPECT_TRUE(set_threw);
	EXPECT_TRUE(claim_threw);
	EXPECT_NO_THROW(writer_.set(handle, 1.0)); // the owning thread is unaffected
}

TEST_F(ClaimedDofCore, SetRejectsInvalidValues)
{
	ScopedDofWriteWindow window(core_, *model_, kGen, DofWriteWindowKind::kLoad);
	const auto handle = core_.ClaimDofParam("arm_joint", ModelEditField::kDofDamping);
	EXPECT_THROW(writer_.set(handle, std::numeric_limits<double>::quiet_NaN()), std::invalid_argument);
	EXPECT_THROW(writer_.set(handle, std::numeric_limits<double>::infinity()), std::invalid_argument);
	EXPECT_THROW(writer_.set(handle, -0.1), std::invalid_argument);
}

TEST_F(ClaimedDofCore, WindowOpensOnceAndClosesIdempotently)
{
	EXPECT_EQ(core_.dof_write_window(), DofWriteWindowKind::kClosed);
	{
		ScopedDofWriteWindow window(core_, *model_, kGen, DofWriteWindowKind::kLoad);
		EXPECT_EQ(core_.dof_write_window(), DofWriteWindowKind::kLoad);
		EXPECT_THROW(core_.OpenDofWriteWindow(*model_, kGen, DofWriteWindowKind::kLastStage), std::logic_error);
		EXPECT_EQ(core_.dof_write_window(), DofWriteWindowKind::kLoad);
	}
	EXPECT_EQ(core_.dof_write_window(), DofWriteWindowKind::kClosed);
	EXPECT_THROW(core_.OpenDofWriteWindow(*model_, kGen, DofWriteWindowKind::kClosed), std::invalid_argument);
	EXPECT_NO_THROW(core_.CloseDofWriteWindow());
}

TEST_F(ClaimedDofCore, QuiescingPluginsEndsTheClaim)
{
	const auto handle = ClaimInLoad("arm_joint", ModelEditField::kDofDamping);
	core_.QuiescePlugins();

	// Batch path is free again, and the old handle is dead even inside a window.
	ModelEditBatch batch;
	batch.joint_edits.push_back({ "arm_joint", ModelEditField::kDofDamping, 0.5 });
	EXPECT_FALSE(core_.PollModelEditBatch(core_.SubmitModelEditBatch(batch)).has_value());
	ScopedDofWriteWindow window(core_, *model_, kGen, DofWriteWindowKind::kLastStage);
	EXPECT_THROW(writer_.set(handle, 1.0), std::logic_error);
}

TEST_F(ClaimedDofCore, StaleHandleCannotAliasAClaimMadeAfterQuiesce)
{
	const auto stale = ClaimInLoad("arm_joint", ModelEditField::kDofDamping);
	core_.QuiescePlugins();
	// Same Model Generation, same key, same slot 0: only the claim itself tells the two apart.
	const auto fresh = ClaimInLoad("arm_joint", ModelEditField::kDofDamping);

	ScopedDofWriteWindow window(core_, *model_, kGen, DofWriteWindowKind::kLastStage);
	EXPECT_THROW(writer_.set(stale, 1.0), std::logic_error);
	EXPECT_NO_THROW(writer_.set(fresh, 1.0));
}

TEST_F(ClaimedDofCore, StaleHandleCannotAliasAClaimMadeAfterRebind)
{
	struct NoPlugins final : IPluginAdapterFactory
	{
		std::vector<std::unique_ptr<IPluginAdapter>> CreateAdapters() override { return {}; }
	} factory;
	core_.AttachPluginFactory(factory);

	DofParamHandle stale;
	{
		ScopedDofWriteWindow window(core_, *model_, kGen, DofWriteWindowKind::kLoad);
		core_.RebindPlugins(model_.get(), data_.get(), kGen);
		stale = core_.ClaimDofParam("arm_joint", ModelEditField::kDofDamping);
	}
	DofParamHandle fresh;
	{
		ScopedDofWriteWindow window(core_, *model_, kGen, DofWriteWindowKind::kLoad);
		core_.RebindPlugins(model_.get(), data_.get(), kGen);
		fresh = core_.ClaimDofParam("arm_joint", ModelEditField::kDofDamping);
		EXPECT_THROW(writer_.set(stale, 1.0), std::logic_error);
		EXPECT_NO_THROW(writer_.set(fresh, 1.0));
	}
	core_.QuiescePlugins();
}

// Claims in Load, then fails (or throws) the way a plugin does when a later step of its Load goes wrong.
class ClaimThenFailAdapter final : public IPluginAdapter
{
public:
	ClaimThenFailAdapter(MiddlewareCore &core, bool throws) : core_(core), throws_(throws) {}
	const std::string &Name() const override { return name_; }
	const std::string &Type() const override { return name_; }
	bool Load(const mjModel *, mjData *, std::string &error) override
	{
		core_.ClaimDofParam("arm_joint", ModelEditField::kDofDamping);
		if (throws_) {
			throw std::runtime_error("load blew up");
		}
		error = "load failed";
		return false;
	}
	void Control(const mjModel *, mjData *) override {}
	void Passive(const mjModel *, mjData *) override {}
	void Render(const mjModel *, mjData *, mjvScene *) override {}
	void LastStage(const mjModel *, mjData *) override {}
	void Reset() override {}
	void GeometryChanged(const mjModel *, mjData *, int) override {}
	PluginStat Statistics() const override { return {}; }
	void *BackendObject() override { return nullptr; }

private:
	MiddlewareCore &core_;
	bool throws_;
	std::string name_ = "claim_then_fail";
};

struct ClaimThenFailFactory final : IPluginAdapterFactory
{
	ClaimThenFailFactory(MiddlewareCore &core, bool throws) : core_(core), throws_(throws) {}
	std::vector<std::unique_ptr<IPluginAdapter>> CreateAdapters() override
	{
		std::vector<std::unique_ptr<IPluginAdapter>> adapters;
		adapters.push_back(std::make_unique<ClaimThenFailAdapter>(core_, throws_));
		return adapters;
	}
	MiddlewareCore &core_;
	bool throws_;
};

TEST_F(ClaimedDofCore, FailedPluginLoadLeavesNoOrphanClaim)
{
	for (const bool throws : { false, true }) {
		ClaimThenFailFactory factory(core_, throws);
		core_.AttachPluginFactory(factory);
		PluginLoadReport report;
		{
			ScopedDofWriteWindow window(core_, *model_, kGen, DofWriteWindowKind::kLoad);
			report = core_.RebindPlugins(model_.get(), data_.get(), kGen);
		}
		ASSERT_FALSE(report.failures.empty()) << "throws=" << throws;

		// The key is free again: a batch lands and a new claim is possible.
		ModelEditBatch batch;
		batch.joint_edits.push_back({ "arm_joint", ModelEditField::kDofDamping, 0.5 });
		const auto id = core_.SubmitModelEditBatch(batch);
		EXPECT_FALSE(core_.PollModelEditBatch(id).has_value()) << "throws=" << throws;
		core_.ApplyPendingModelEdits(*model_, *data_);
		EXPECT_TRUE(core_.PollModelEditBatch(id)->ok) << "throws=" << throws;
		EXPECT_NO_THROW(ClaimInLoad("arm_joint", ModelEditField::kDofDamping)) << "throws=" << throws;
		core_.QuiescePlugins();
	}
}

// --- Claimed DOF writes: what the next mj_step sees ---

class ClaimedDofWrite : public ClaimedDofCore
{
protected:
	static constexpr double kQvel = 2.0;

	// Runs one step from a moving state; returns qfrc_passive of the claimed dof (mj_passive reads dof_damping).
	double StepPassiveForce()
	{
		data_->qvel[joint_dof_] = kQvel;
		mj_step(model_.get(), data_.get());
		return data_->qfrc_passive[joint_dof_];
	}

	// frictionloss value of the dof's friction constraint row after a step; -1 when mj_makeConstraint dropped it.
	double StepFrictionlossRow()
	{
		data_->qvel[joint_dof_] = kQvel;
		mj_step(model_.get(), data_.get());
		for (int i = 0; i < data_->nefc; ++i) {
			if (data_->efc_type[i] == mjCNSTR_FRICTION_DOF && data_->efc_id[i] == joint_dof_) {
				return data_->efc_frictionloss[i];
			}
		}
		return -1.0;
	}
};

TEST_F(ClaimedDofWrite, LoadSetDampingIsSeenByTheFirstStep)
{
	{
		ScopedDofWriteWindow window(core_, *model_, kGen, DofWriteWindowKind::kLoad);
		const auto handle = core_.ClaimDofParam("arm_joint", ModelEditField::kDofDamping);
		writer_.set(handle, 1.5);
		EXPECT_DOUBLE_EQ(model_->dof_damping[joint_dof_], 1.5) << "set writes through immediately";
	}
	EXPECT_NEAR(StepPassiveForce(), -1.5 * kQvel, 1e-12) << "compile-time damping 0.2 would give -0.4";
}

TEST_F(ClaimedDofWrite, LoadSetFrictionlossIsSeenByTheFirstStep)
{
	{
		ScopedDofWriteWindow window(core_, *model_, kGen, DofWriteWindowKind::kLoad);
		const auto handle = core_.ClaimDofParam("arm_joint", ModelEditField::kDofFrictionloss);
		writer_.set(handle, 0.8);
	}
	EXPECT_DOUBLE_EQ(StepFrictionlossRow(), 0.8) << "compile-time frictionloss 0.3 would give 0.3";
}

TEST_F(ClaimedDofWrite, ZeroFrictionlossDropsTheRowWithoutACoreFloor)
{
	{
		ScopedDofWriteWindow window(core_, *model_, kGen, DofWriteWindowKind::kLoad);
		const auto handle = core_.ClaimDofParam("arm_joint", ModelEditField::kDofFrictionloss);
		writer_.set(handle, 0.0);
	}
	EXPECT_DOUBLE_EQ(model_->dof_frictionloss[joint_dof_], 0.0);
	EXPECT_DOUBLE_EQ(StepFrictionlossRow(), -1.0);
}

TEST_F(ClaimedDofWrite, LastStageSetIsSeenByTheNextStepNotTheOneThatJustRan)
{
	const auto handle   = ClaimInLoad("arm_joint", ModelEditField::kDofDamping);
	const double before = StepPassiveForce();
	EXPECT_NEAR(before, -0.2 * kQvel, 1e-12);

	{
		ScopedDofWriteWindow window(core_, *model_, kGen, DofWriteWindowKind::kLastStage);
		writer_.set(handle, 3.0);
		EXPECT_DOUBLE_EQ(model_->dof_damping[joint_dof_], 3.0);
	}
	EXPECT_DOUBLE_EQ(data_->qfrc_passive[joint_dof_], before) << "the finished step is not recomputed";

	EXPECT_NEAR(StepPassiveForce(), -3.0 * kQvel, 1e-12);
}

TEST_F(ClaimedDofWrite, SetLeavesOtherDofsAlone)
{
	const int other = 1 - joint_dof_;
	ASSERT_EQ(model_->nv, 2);
	const double other_before = model_->dof_damping[other];
	{
		ScopedDofWriteWindow window(core_, *model_, kGen, DofWriteWindowKind::kLoad);
		writer_.set(core_.ClaimDofParam("arm_joint", ModelEditField::kDofDamping), 4.0);
	}
	EXPECT_DOUBLE_EQ(model_->dof_damping[joint_dof_], 4.0);
	EXPECT_DOUBLE_EQ(model_->dof_damping[other], other_before);
}

TEST_F(ClaimedDofWrite, InvalidSetLeavesTheModelUnchanged)
{
	ScopedDofWriteWindow window(core_, *model_, kGen, DofWriteWindowKind::kLoad);
	const auto damping  = core_.ClaimDofParam("arm_joint", ModelEditField::kDofDamping);
	const auto friction = core_.ClaimDofParam("arm_joint", ModelEditField::kDofFrictionloss);
	for (const double bad :
	     { std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity(), -0.5 }) {
		EXPECT_THROW(writer_.set(damping, bad), std::invalid_argument);
		EXPECT_THROW(writer_.set(friction, bad), std::invalid_argument);
	}
	EXPECT_DOUBLE_EQ(model_->dof_damping[joint_dof_], 0.2);
	EXPECT_DOUBLE_EQ(model_->dof_frictionloss[joint_dof_], 0.3);
}

TEST_F(ClaimedDofWrite, SetOutsideTheWindowLeavesTheModelUnchanged)
{
	const auto handle = ClaimInLoad("arm_joint", ModelEditField::kDofDamping);
	EXPECT_THROW(writer_.set(handle, 9.0), std::logic_error);
	EXPECT_DOUBLE_EQ(model_->dof_damping[joint_dof_], 0.2);
}

TEST_F(ClaimedDofWrite, RebindRestoresClaimTimeValues)
{
	struct NoPlugins final : IPluginAdapterFactory
	{
		std::vector<std::unique_ptr<IPluginAdapter>> CreateAdapters() override { return {}; }
	} factory;
	core_.AttachPluginFactory(factory);
	{
		ScopedDofWriteWindow window(core_, *model_, kGen, DofWriteWindowKind::kLoad);
		core_.RebindPlugins(model_.get(), data_.get(), kGen);
		const auto damping  = core_.ClaimDofParam("arm_joint", ModelEditField::kDofDamping);
		const auto friction = core_.ClaimDofParam("arm_joint", ModelEditField::kDofFrictionloss);
		writer_.set(damping, 5.0);
		writer_.set(friction, 6.0);
		writer_.set(damping, 7.0);
	}
	{
		ScopedDofWriteWindow last(core_, *model_, kGen, DofWriteWindowKind::kLastStage);
		EXPECT_DOUBLE_EQ(model_->dof_damping[joint_dof_], 7.0);
	}
	{
		// The next Plugin Generation drops the claims of the previous one: values go back to claim time.
		ScopedDofWriteWindow window(core_, *model_, kGen, DofWriteWindowKind::kLoad);
		core_.RebindPlugins(model_.get(), data_.get(), kGen);
		EXPECT_DOUBLE_EQ(model_->dof_damping[joint_dof_], 0.2);
		EXPECT_DOUBLE_EQ(model_->dof_frictionloss[joint_dof_], 0.3);
	}
	core_.QuiescePlugins();
}

TEST_F(ClaimedDofWrite, QuiesceWithTheLiveModelRestoresClaimTimeValues)
{
	ScopedDofWriteWindow window(core_, *model_, kGen, DofWriteWindowKind::kLoad);
	writer_.set(core_.ClaimDofParam("arm_joint", ModelEditField::kDofDamping), 5.0);
	core_.QuiescePlugins();
	EXPECT_DOUBLE_EQ(model_->dof_damping[joint_dof_], 0.2);
}

TEST_F(ClaimedDofWrite, FailedPluginLoadRestoresWhatItSeeded)
{
	struct SeedThenFailAdapter final : IPluginAdapter
	{
		SeedThenFailAdapter(MiddlewareCore &core) : core_(core) {}
		const std::string &Name() const override { return name_; }
		const std::string &Type() const override { return name_; }
		bool Load(const mjModel *, mjData *, std::string &error) override
		{
			DofParamWriter(core_).set(core_.ClaimDofParam("arm_joint", ModelEditField::kDofDamping), 8.0);
			error = "load failed after seeding";
			return false;
		}
		void Control(const mjModel *, mjData *) override {}
		void Passive(const mjModel *, mjData *) override {}
		void Render(const mjModel *, mjData *, mjvScene *) override {}
		void LastStage(const mjModel *, mjData *) override {}
		void Reset() override {}
		void GeometryChanged(const mjModel *, mjData *, int) override {}
		PluginStat Statistics() const override { return {}; }
		void *BackendObject() override { return nullptr; }
		MiddlewareCore &core_;
		std::string name_ = "seed_then_fail";
	};
	struct Factory final : IPluginAdapterFactory
	{
		Factory(MiddlewareCore &core) : core_(core) {}
		std::vector<std::unique_ptr<IPluginAdapter>> CreateAdapters() override
		{
			std::vector<std::unique_ptr<IPluginAdapter>> adapters;
			adapters.push_back(std::make_unique<SeedThenFailAdapter>(core_));
			return adapters;
		}
		MiddlewareCore &core_;
	} factory(core_);
	core_.AttachPluginFactory(factory);

	PluginLoadReport report;
	{
		ScopedDofWriteWindow window(core_, *model_, kGen, DofWriteWindowKind::kLoad);
		report = core_.RebindPlugins(model_.get(), data_.get(), kGen);
	}
	ASSERT_FALSE(report.failures.empty());
	EXPECT_DOUBLE_EQ(model_->dof_damping[joint_dof_], 0.2) << "a failed Load must not leave its seed behind";
	core_.QuiescePlugins();
}

TEST_F(ClaimedDofWrite, QuiesceAfterTheModelIsGoneNeverTouchesIt)
{
	// The host frees the old model before it quiesces (reload, recompile): no window, nothing to restore into.
	{
		ScopedDofWriteWindow window(core_, *model_, kGen, DofWriteWindowKind::kLoad);
		writer_.set(core_.ClaimDofParam("arm_joint", ModelEditField::kDofDamping), 5.0);
	}
	model_.reset();
	EXPECT_NO_THROW(core_.QuiescePlugins());
}

TEST_F(ClaimedDofWrite, WindowOnAnotherModelDoesNotRestoreIntoIt)
{
	// Recompile: the claims were made on the old model, the window now holds the new one (new generation).
	{
		ScopedDofWriteWindow window(core_, *model_, kGen, DofWriteWindowKind::kLoad);
		writer_.set(core_.ClaimDofParam("arm_joint", ModelEditField::kDofDamping), 5.0);
	}
	char err[512] = "";
	mjSpec *spec  = mj_parseXMLString(kXml, nullptr, err, sizeof(err));
	ASSERT_NE(spec, nullptr) << err;
	std::unique_ptr<mjModel, ModelDeleter> fresh(mj_compile(spec, nullptr));
	mj_deleteSpec(spec);
	fresh->dof_damping[joint_dof_] = 0.77;
	{
		ScopedDofWriteWindow window(core_, *fresh, ModelGeneration(kGen.value() + 1), DofWriteWindowKind::kLoad);
		core_.QuiescePlugins();
	}
	EXPECT_DOUBLE_EQ(fresh->dof_damping[joint_dof_], 0.77);
	EXPECT_DOUBLE_EQ(model_->dof_damping[joint_dof_], 5.0) << "the replaced model is dead to Core, not restored";
}

TEST(DofSpanHelpers, FreeAndBallJointsSpanSixAndThreeDofs)
{
	constexpr const char *xml = R"(
<mujoco><worldbody>
  <body name="a"><freejoint name="free"/><geom size="0.1" mass="1"/></body>
  <body name="b" pos="1 0 0"><joint name="ball" type="ball"/><geom size="0.1" mass="1"/></body>
</worldbody></mujoco>)";
	char err[512]             = "";
	mjSpec *spec              = mj_parseXMLString(xml, nullptr, err, sizeof(err));
	ASSERT_NE(spec, nullptr) << err;
	std::unique_ptr<mjModel, ModelDeleter> model(mj_compile(spec, nullptr));
	mj_deleteSpec(spec);
	ASSERT_NE(model, nullptr);

	const auto free_span = FindJointDofSpan(*model, "free");
	ASSERT_TRUE(free_span.has_value());
	EXPECT_EQ(free_span->count, 6);
	const auto ball_span = FindJointDofSpan(*model, "ball");
	ASSERT_TRUE(ball_span.has_value());
	EXPECT_EQ(ball_span->count, 3);
	EXPECT_FALSE(FindJointDofSpan(*model, "nope").has_value());

	WriteDofSpan(*model, ModelEditField::kDofDamping, *ball_span, 0.7);
	for (int i = 0; i < 3; ++i) {
		EXPECT_DOUBLE_EQ(model->dof_damping[ball_span->adr + i], 0.7);
	}
	EXPECT_THROW(WriteDofSpan(*model, ModelEditField::kActuatorGainprm, *ball_span, 1.0), std::logic_error);
}

} // namespace
} // namespace mujoco_nexus::middleware
