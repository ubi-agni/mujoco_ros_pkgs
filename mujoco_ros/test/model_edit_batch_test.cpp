#include <gtest/gtest.h>

#include <mujoco_ros/middleware/middleware_core.hpp>
#include <mujoco_ros/model_edit_batch.hpp>

#include "middleware_fakes.hpp"

#include <mujoco/mujoco.h>

#include <cmath>
#include <limits>
#include <memory>
#include <string>

namespace mujoco_ros::middleware {
namespace {

using namespace test_support;

constexpr const char *kXml = R"(
<mujoco>
  <worldbody>
    <body name="link">
      <joint name="arm_joint" type="hinge" axis="0 0 1" armature="0.1" damping="0.2" frictionloss="0.3"/>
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

} // namespace
} // namespace mujoco_ros::middleware
