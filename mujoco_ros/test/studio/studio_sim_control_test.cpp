#include <gtest/gtest.h>

#include <mujoco/mujoco.h>
#include <studio/launcher.h>
#include <studio/sim/sim_control.h>
#include <studio/ux/plugin.h>

#include <signal.h>
#include <unistd.h>

#include <atomic>
#include <cstdlib>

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

} // namespace
