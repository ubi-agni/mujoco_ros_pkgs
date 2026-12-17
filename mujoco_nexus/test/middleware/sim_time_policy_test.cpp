#include <gtest/gtest.h>

#include <mujoco/mujoco.h>
#include <mujoco_nexus/middleware/i_time_publisher.hpp>
#include <mujoco_nexus/middleware/sim_time_policy.hpp>

#include <limits>
#include <memory>
#include <vector>

namespace mujoco_nexus::middleware {
namespace {

constexpr char kPendulum[] = R"(
<mujoco>
  <option timestep="0.002"/>
  <worldbody>
    <body pos="0 0 1">
      <joint name="hinge" type="hinge" axis="0 1 0"/>
      <geom type="capsule" fromto="0 0 0 0.3 0 0" size="0.02" mass="1"/>
    </body>
  </worldbody>
</mujoco>
)";
constexpr int kSteps       = 50;

struct RecordingPublisher final : ITimePublisher
{
	void PublishSimTime(mjtNum sim_time) override { published.push_back(sim_time); }

	int Decreases() const
	{
		int decreases = 0;
		for (std::size_t i = 1; i < published.size(); ++i) {
			decreases += published[i] < published[i - 1] ? 1 : 0;
		}
		return decreases;
	}

	std::vector<mjtNum> published;
};

struct ModelDeleter
{
	void operator()(mjModel *m) const { mj_deleteModel(m); }
};
struct DataDeleter
{
	void operator()(mjData *d) const { mj_deleteData(d); }
};
using ModelPtr = std::unique_ptr<mjModel, ModelDeleter>;
using DataPtr  = std::unique_ptr<mjData, DataDeleter>;

ModelPtr LoadPendulum()
{
	char error[1000] = "";
	mjSpec *spec     = mj_parseXMLString(kPendulum, nullptr, error, sizeof(error));
	if (spec == nullptr) {
		ADD_FAILURE() << error;
		return nullptr;
	}
	ModelPtr model(mj_compile(spec, nullptr));
	mj_deleteSpec(spec);
	return model;
}

// Drives a policy the way the host does: one bound model, then steps that go through OnUpdate and OnStep.
class SimTimePolicyTest : public ::testing::TestWithParam<bool>
{
protected:
	void SetUp() override
	{
		model_ = LoadPendulum();
		ASSERT_NE(model_, nullptr);
		data_.reset(mj_makeData(model_.get()));
		policy_ = std::make_unique<SimTimePolicy>(GetParam(), clock_);
		policy_->OnModelBound(*data_);
		data_->qvel[0] = 1;
	}

	void Step(int n)
	{
		for (int i = 0; i < n; ++i) {
			policy_->OnUpdate(*model_, *data_);
			mj_step(model_.get(), data_.get());
			policy_->OnStep(*data_);
		}
	}

	mjtNum LastPublished() const { return clock_.published.back(); }

	RecordingPublisher clock_;
	ModelPtr model_;
	DataPtr data_;
	std::unique_ptr<SimTimePolicy> policy_;
};

TEST_P(SimTimePolicyTest, ResetDoesNotClearTime)
{
	Step(kSteps);
	const mjtNum before = LastPublished();
	ASSERT_GT(before, 0);

	mj_resetData(model_.get(), data_.get());
	policy_->OnReset(*data_);
	EXPECT_EQ(data_->time, before);

	Step(kSteps);
	EXPECT_GT(LastPublished(), before);
	EXPECT_EQ(clock_.Decreases(), 0);
}

TEST_P(SimTimePolicyTest, AutomaticResetInsideAStepDoesNotClearTime)
{
	Step(kSteps);
	const mjtNum before = LastPublished();

	// MuJoCo resets the data inside mj_step when the velocity is not finite.
	data_->qvel[0] = std::numeric_limits<mjtNum>::quiet_NaN();
	policy_->OnUpdate(*model_, *data_);
	mj_step(model_.get(), data_.get());
	ASSERT_LT(data_->time, before) << "mj_step did not reset the diverged state";
	EXPECT_TRUE(policy_->OnStep(*data_));
	EXPECT_GE(data_->time, before);

	Step(kSteps);
	EXPECT_EQ(clock_.Decreases(), 0);
}

// mjcb_passive is a plain function pointer, so the in-step hook reaches the policy through globals.
SimTimePolicy *in_step_policy = nullptr;
std::vector<mjtNum> in_step_times;

void PassiveInStep(const mjModel *, mjData *data)
{
	in_step_policy->OnInStep(*data);
	in_step_times.push_back(data->time);
}

TEST_P(SimTimePolicyTest, AutomaticResetIsCaughtBeforePluginsCompute)
{
	Step(kSteps);
	const mjtNum before = LastPublished();

	in_step_policy = policy_.get();
	in_step_times.clear();
	mjcb_passive   = &PassiveInStep;
	data_->qvel[0] = std::numeric_limits<mjtNum>::quiet_NaN();
	policy_->OnUpdate(*model_, *data_);
	mj_step(model_.get(), data_.get());
	const bool reset_after_step = policy_->OnStep(*data_);
	mjcb_passive                = nullptr;

	ASSERT_GT(data_->warning[mjWARN_BADQVEL].number, 0) << "mj_step did not reset the diverged state";
	ASSERT_FALSE(in_step_times.empty());
	for (const mjtNum t : in_step_times) {
		EXPECT_EQ(t, before);
	}
	EXPECT_FALSE(reset_after_step);
	EXPECT_GT(LastPublished(), before);
	EXPECT_EQ(clock_.Decreases(), 0);
}

TEST_P(SimTimePolicyTest, ReloadResetsTimeOnlyWithRewind)
{
	Step(kSteps);
	const mjtNum before = LastPublished();
	ASSERT_GT(before, 0);

	// A reload binds fresh data at the model's initial time.
	DataPtr reloaded(mj_makeData(model_.get()));
	const mjtNum initial = reloaded->time;
	policy_->OnModelBound(*reloaded);

	if (GetParam()) {
		EXPECT_EQ(reloaded->time, initial);
		EXPECT_EQ(LastPublished(), initial);
	} else {
		EXPECT_EQ(reloaded->time, before);
		EXPECT_EQ(clock_.Decreases(), 0);
	}
}

TEST_P(SimTimePolicyTest, ScrubFollowsStateWithRewindAndStaysMonotonicWithout)
{
	Step(kSteps);
	std::vector<mjtNum> earlier(mj_stateSize(model_.get(), mjSTATE_INTEGRATION));
	mj_getState(model_.get(), data_.get(), earlier.data(), mjSTATE_INTEGRATION);
	const mjtNum earlier_time = data_->time;
	Step(kSteps);
	const mjtNum before = LastPublished();

	// History scrub while paused: Studio restores a recorded state and the host sees it on its next update.
	mj_setState(model_.get(), data_.get(), earlier.data(), mjSTATE_INTEGRATION);
	policy_->OnUpdate(*model_, *data_);

	if (GetParam()) {
		EXPECT_EQ(data_->time, earlier_time);
		EXPECT_EQ(LastPublished(), earlier_time);
	} else {
		EXPECT_GE(data_->time, before + model_->opt.timestep);
		EXPECT_EQ(LastPublished(), data_->time);
		Step(kSteps);
		EXPECT_EQ(clock_.Decreases(), 0);
	}
}

TEST_P(SimTimePolicyTest, UnchangedStateDoesNotPublish)
{
	Step(kSteps);
	const auto pushes = clock_.published.size();
	policy_->OnUpdate(*model_, *data_);
	policy_->OnUpdate(*model_, *data_);
	EXPECT_EQ(clock_.published.size(), pushes);
}

INSTANTIATE_TEST_SUITE_P(Rewind, SimTimePolicyTest, ::testing::Bool(), [](const ::testing::TestParamInfo<bool> &info) {
	return info.param ? "Enabled" : "Disabled";
});

} // namespace
} // namespace mujoco_nexus::middleware
