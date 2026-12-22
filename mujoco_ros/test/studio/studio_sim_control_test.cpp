#include <gtest/gtest.h>

#include <mujoco/mujoco.h>
#include <studio/launcher.h>
#include <studio/sim/sim_control.h>
#include <studio/ux/gui.h>
#include <studio/ux/plugin.h>

#include <signal.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <limits>

namespace {

using mujoco::studio::ModelPlugin;
using mujoco::studio::SimControl;
using PauseState = mujoco::studio::StepControl::PauseState;

constexpr int kStepsBeforePause = 20;
constexpr int kUpdatesPerCheck  = 200;
constexpr int kMaxUpdates       = 20000;

// Drives the sim control port from the physics thread (the only thread allowed to use it) and
// records how Studio stepped in response. Results are read after LaunchStudio returns.
struct PortProbe
{
	enum class Phase
	{
		kRunning,
		kPaused,
		kSingleStep,
		kResumed,
		kDone
	};

	std::atomic<SimControl *> port{ nullptr };
	Phase phase       = Phase::kRunning;
	int steps         = 0;
	int phase_updates = 0;
	int total_updates = 0;
	int steps_mark    = 0;
	mjtNum time_mark  = 0;

	int model_nq               = 0;
	bool timed_out             = false;
	int steps_while_paused     = -1;
	mjtNum time_while_paused   = -1;
	bool reported_paused       = false;
	int steps_after_single     = -1;
	bool resumed               = false;
	bool reported_unpaused     = false;
	float speed_after_set_37pc = -1;

	void Finish()
	{
		phase = Phase::kDone;
		// Studio's SDL window turns SIGINT into a regular quit, so LaunchStudio returns normally.
		kill(getpid(), SIGINT);
	}

	void Update(SimControl &p, const mjData *d)
	{
		++phase_updates;
		switch (phase) {
			case Phase::kRunning:
				if (steps >= kStepsBeforePause) {
					p.SetPauseState(PauseState::kNormalPaused);
					steps_mark    = steps;
					time_mark     = d->time;
					phase         = Phase::kPaused;
					phase_updates = 0;
				}
				break;
			case Phase::kPaused:
				if (phase_updates >= kUpdatesPerCheck) {
					steps_while_paused = steps - steps_mark;
					time_while_paused  = d->time - time_mark;
					reported_paused    = p.GetPauseState() == PauseState::kNormalPaused;
					p.RequestSingleStep();
					phase         = Phase::kSingleStep;
					phase_updates = 0;
				}
				break;
			case Phase::kSingleStep:
				if (phase_updates >= kUpdatesPerCheck) {
					steps_after_single = steps - steps_mark;
					p.SetPauseState(PauseState::kUnpaused);
					steps_mark = steps;
					phase      = Phase::kResumed;
				}
				break;
			case Phase::kResumed:
				if (steps >= steps_mark + kStepsBeforePause) {
					resumed           = true;
					reported_unpaused = p.GetPauseState() == PauseState::kUnpaused;
					p.SetSpeed(37.f);
					speed_after_set_37pc = p.GetSpeed();
					Finish();
				}
				break;
			case Phase::kDone:
				break;
		}
	}
};

PortProbe probe;

bool DoUpdate(ModelPlugin * /*self*/, mjModel * /*m*/, mjData *d)
{
	SimControl *port = probe.port.load();
	if (port == nullptr || probe.phase == PortProbe::Phase::kDone) {
		return false;
	}
	if (++probe.total_updates > kMaxUpdates) {
		probe.timed_out = true;
		probe.Finish();
		return false;
	}
	probe.Update(*port, d);
	return false;
}

TEST(StudioSimControl, PauseSingleStepAndSpeedThroughPortDriveStudioStepping)
{
	ModelPlugin plugin;
	plugin.name              = "studio_sim_control_test.probe";
	plugin.post_model_loaded = [](ModelPlugin *, const mjModel *m, const char *) { probe.model_nq = m->nq; };
	plugin.do_update         = &DoUpdate;
	plugin.post_step         = [](ModelPlugin *, const mjModel *, mjData *) { ++probe.steps; };
	mujoco::studio::RegisterPlugin(plugin);
	ASSERT_EQ(setenv("HOME", TEST_STUDIO_HOME, 1), 0);

	mujoco::studio::LauncherConfig config;
	config.window_width  = 320;
	config.window_height = 240;
	config.model_file    = TEST_MODEL_FILE;
	config.gfx_mode      = "opengl_headless";
	config.on_app_ready  = [](SimControl &port) { probe.port.store(&port); };

	char arg0[]  = "studio_sim_control_test";
	char *argv[] = { arg0, nullptr };
	ASSERT_EQ(mujoco::studio::LaunchStudio(1, argv, config), 0);

	EXPECT_GT(probe.model_nq, 0);
	ASSERT_FALSE(probe.timed_out) << "stuck in phase " << static_cast<int>(probe.phase);
	EXPECT_EQ(probe.steps_while_paused, 0);
	EXPECT_EQ(probe.time_while_paused, 0);
	EXPECT_TRUE(probe.reported_paused);
	EXPECT_EQ(probe.steps_after_single, 1);
	EXPECT_TRUE(probe.resumed);
	EXPECT_TRUE(probe.reported_unpaused);
	// 40% is the GUI speed preset nearest to 37%.
	EXPECT_FLOAT_EQ(probe.speed_after_set_37pc, 40.f);
}

// StepControl against a hand-driven clock: `now` moves only when the test says so, plus `tick` on every read so a
// free-running Advance can hit its CPU budget.
struct FakeClock
{
	mujoco::studio::Clock::time_point now{ std::chrono::seconds(1) };
	std::chrono::microseconds tick{ 0 };

	mujoco::studio::ClockFn Fn()
	{
		return [this] {
			const auto t = now;
			now += tick;
			return t;
		};
	}
};

class StepControlFakeClock : public ::testing::Test
{
protected:
	void SetUp() override
	{
		char error[256] = "";
		model_          = mj_loadXML(TEST_MODEL_FILE, nullptr, error, sizeof(error));
		ASSERT_NE(model_, nullptr) << error;
		data_ = mj_makeData(model_);
	}
	void TearDown() override
	{
		mj_deleteData(data_);
		mj_deleteModel(model_);
	}

	// Sim time reached by the Advance that follows a resync step and 50 ms of wall time.
	double SimTimeAfter50ms(float speed)
	{
		FakeClock clock;
		mujoco::studio::StepControl control(clock.Fn());
		mj_resetData(model_, data_);
		control.SetSpeed(speed);
		EXPECT_EQ(control.Advance(model_, data_), mujoco::studio::StepControl::Status::kOk);
		clock.now += std::chrono::milliseconds(50);
		EXPECT_EQ(control.Advance(model_, data_), mujoco::studio::StepControl::Status::kOk);
		return data_->time;
	}

	mjModel *model_ = nullptr;
	mjData *data_   = nullptr;
};

TEST_F(StepControlFakeClock, BoundedSpeedStopsOnceSimulationCaughtUp)
{
	const double t = SimTimeAfter50ms(100.f);
	EXPECT_NEAR(t, 0.05, 2 * model_->opt.timestep);
}

TEST_F(StepControlFakeClock, DoubleSpeedAdvancesTwiceAsFastAsRealTime)
{
	EXPECT_NEAR(SimTimeAfter50ms(200.f), 2 * SimTimeAfter50ms(100.f), 4 * model_->opt.timestep);
}

TEST_F(StepControlFakeClock, UnboundStepsUntilCpuBudgetIsSpent)
{
	FakeClock clock;
	clock.tick = std::chrono::milliseconds(1);
	mujoco::studio::StepControl control(clock.Fn());
	control.SetSpeed(std::numeric_limits<float>::infinity());

	// The first Advance resyncs and steps once; the next runs free instead of re-syncing to a wall-clock target.
	EXPECT_EQ(control.Advance(model_, data_), mujoco::studio::StepControl::Status::kOk);
	EXPECT_EQ(data_->time, model_->opt.timestep);
	EXPECT_EQ(control.Advance(model_, data_), mujoco::studio::StepControl::Status::kOk);
	const double steps = data_->time / model_->opt.timestep - 1;
	// Each clock read costs 1 ms against the 12 ms budget.
	EXPECT_GE(steps, 10);
	EXPECT_LE(steps, 13);
}

TEST_F(StepControlFakeClock, UnboundResyncsToSingleStepAfterPauseThenRunsFree)
{
	FakeClock clock;
	clock.tick = std::chrono::milliseconds(1);
	mujoco::studio::StepControl control(clock.Fn());
	control.SetSpeed(std::numeric_limits<float>::infinity());
	control.Advance(model_, data_);
	control.Advance(model_, data_);

	control.SetPauseState(mujoco::studio::StepControl::PauseState::kNormalPaused);
	EXPECT_EQ(control.Advance(model_, data_), mujoco::studio::StepControl::Status::kPaused);
	control.SetPauseState(mujoco::studio::StepControl::PauseState::kUnpaused);

	const double before = data_->time;
	EXPECT_EQ(control.Advance(model_, data_), mujoco::studio::StepControl::Status::kOk);
	EXPECT_EQ(data_->time, before + model_->opt.timestep);
	control.Advance(model_, data_);
	EXPECT_GE(data_->time - before, 10 * model_->opt.timestep);
}

int IndexOfPercentPreset(float percent)
{
	for (int i = 0; i < static_cast<int>(mujoco::studio::kPercentRealTime.size()); ++i) {
		const float value = std::stof(mujoco::studio::kPercentRealTime[i]);
		if (std::isinf(percent) ? std::isinf(value) : value == percent) {
			return i;
		}
	}
	return -1;
}

// Unbound or exact speeds can leave the GUI index on a preset the speed does not match; choosing that preset must
// still apply it, or the GUI cannot undo the speed with one click.
TEST(StudioSimControl, ChoosingTheCurrentPresetAgainReappliesItAfterAnUnboundSpeed)
{
	FakeClock clock;
	mujoco::studio::StepControl control(clock.Fn());
	const int hundred = IndexOfPercentPreset(100.f);
	ASSERT_GE(hundred, 0);
	int speed_index = hundred;
	SimControl port(&control, &speed_index);
	mujoco::studio::SetSpeedIndex(&control, speed_index, hundred);
	ASSERT_FLOAT_EQ(port.GetSpeed(), 100.f);

	// Bypass SimControl so the index stays on 100% while the speed is unbound.
	control.SetSpeed(std::numeric_limits<float>::infinity());
	ASSERT_TRUE(std::isinf(port.GetSpeed()));
	ASSERT_EQ(speed_index, hundred);

	mujoco::studio::SetSpeedIndex(&control, speed_index, hundred);
	EXPECT_FLOAT_EQ(port.GetSpeed(), 100.f);

	port.SetExactSpeed(250.f);
	ASSERT_FLOAT_EQ(port.GetSpeed(), 250.f);
	port.SetSpeed(100.f);
	EXPECT_FLOAT_EQ(port.GetSpeed(), 100.f);
}

TEST(StudioSimControl, GuiPresetsOfferFasterThanRealtimeAndUnbound)
{
	FakeClock clock;
	mujoco::studio::StepControl control(clock.Fn());
	const int hundred = IndexOfPercentPreset(100.f);
	ASSERT_GE(hundred, 0);
	int speed_index = hundred;
	SimControl port(&control, &speed_index);
	mujoco::studio::SetSpeedIndex(&control, speed_index, hundred);

	ASSERT_GE(IndexOfPercentPreset(250.f), 0) << "GUI presets must list 250%";
	ASSERT_GE(IndexOfPercentPreset(std::numeric_limits<float>::infinity()), 0) << "GUI presets must list unbound";

	port.SetSpeed(250.f);
	EXPECT_FLOAT_EQ(port.GetSpeed(), 250.f) << "250% must be a selectable preset, not snapped down to 100%";
	EXPECT_EQ(speed_index, IndexOfPercentPreset(250.f));

	port.SetSpeed(std::numeric_limits<float>::infinity());
	EXPECT_TRUE(std::isinf(port.GetSpeed())) << "UI must reach unbound, not the max finite preset";
	EXPECT_EQ(speed_index, IndexOfPercentPreset(std::numeric_limits<float>::infinity()));
}

} // namespace
