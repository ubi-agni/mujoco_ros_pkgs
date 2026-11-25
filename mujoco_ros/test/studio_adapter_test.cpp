#include <gtest/gtest.h>

#include <mujoco/mujoco.h>
#include <mujoco_ros/middleware/middleware_core.hpp>
#include <mujoco_ros/plugin_adapter.hpp>
#include <mujoco_ros/rendering/render_backend_interface.hpp>
#include <mujoco_ros/studio/studio_adapter.hpp>
#include <mujoco_ros/studio/studio_control_backend.hpp>
#include <studio/launcher.h>
#include <studio/sim/sim_control.h>
#include <studio/ux/plugin.h>

#include <signal.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace {

using namespace std::chrono_literals;
using mujoco::studio::ModelPlugin;
using mujoco::studio::SimControl;
using PauseState = mujoco::studio::StepControl::PauseState;
using Clock      = std::chrono::steady_clock;

constexpr int kStepsBeforeDriving   = 20;
constexpr int kManualSteps          = 3;
constexpr mjtNum kPassiveForce      = 1e-3;
constexpr char kMissingModel[]      = "/nonexistent/studio_adapter_test_missing.xml";
constexpr auto kPhysicsWaitUpperBnd = 3s;
constexpr auto kStallLimit          = 6s;

// Written by the Core-dispatched plugin on the physics thread, read by the driver thread.
struct PluginCounters
{
	std::atomic<int> control{ 0 };
	std::atomic<int> passive{ 0 };
	std::atomic<int> last_stage{ 0 };
	std::atomic<int> null_data{ 0 };
	std::atomic<int> out_of_order{ 0 };
	std::atomic<int> passive_checked{ 0 };
	std::atomic<int> passive_wiped{ 0 };
	std::atomic<int> resets{ 0 };
	// A reset after Passive or Control of the same step came too late: they already computed on the reset state.
	std::atomic<int> resets_mid_step{ 0 };
	// Sim time seen by Passive and Control going back (rewind disabled).
	std::atomic<int> in_step_time_decreases{ 0 };
	std::atomic<const mjData *> data{ nullptr };
	// Physics thread only.
	mjtNum last_in_step_time     = -1;
	char last_phase              = 'L';
	mjtNum written_qfrc_passive0 = 0;
	bool passive_written         = false;
};
PluginCounters plugin_counters;

// Records the sim time pushed through the Core's time port (/clock in the ROS flavors).
struct RecordingClock final : mujoco_ros::middleware::ITimePublisher
{
	void PublishSimTime(mjtNum sim_time) override
	{
		if (sim_time < last.load()) {
			++decreases;
		}
		last.store(sim_time);
		++pushes;
	}
	std::atomic<int> pushes{ 0 };
	std::atomic<mjtNum> last{ -1 };
	// The server runs with sim time rewind disabled by default, so /clock must never go back.
	std::atomic<int> decreases{ 0 };
	// LastStage plugins must already see the time of the step that just finished.
	std::atomic<int> stale_at_last_stage{ 0 };
};
RecordingClock sim_clock;

struct NoConfig final : mujoco_ros::middleware::IConfigSource
{
	std::optional<bool> GetBool(const std::string &) const override { return std::nullopt; }
	std::optional<int> GetInt(const std::string &) const override { return std::nullopt; }
	std::optional<double> GetDouble(const std::string &) const override { return std::nullopt; }
	std::optional<std::string> GetString(const std::string &) const override { return std::nullopt; }
	std::optional<std::vector<std::string>> GetStringList(const std::string &) const override { return std::nullopt; }
};

// What Studio itself did, seen by a separate ModelPlugin that bypasses the Core. Also plays the Studio GUI.
struct StudioProbe
{
	std::atomic<SimControl *> port{ nullptr };
	std::atomic<int> updates{ 0 };
	std::atomic<int> steps{ 0 };
	std::atomic<int> models_loaded{ 0 };
	std::atomic<const mjData *> data{ nullptr };
	std::atomic<bool> paused{ false };
	std::atomic<double> timestep{ -1 };
	std::atomic<bool> gui_pause_request{ false };
	std::atomic<bool> stall{ false };
	std::atomic<bool> stalled{ false };
	std::atomic<bool> load_missing_model{ false };
	// History scrub: record a state, later restore it outside a step the way Studio's timeline does.
	std::atomic<bool> save_state{ false };
	std::atomic<double> saved_time{ -1 };
	std::atomic<bool> restore_state{ false };
	std::atomic<bool> restored{ false };
	std::vector<mjtNum> saved_state; // physics thread only
	// Non-finite velocity: MuJoCo resets the data inside the next mj_step.
	std::atomic<bool> diverge{ false };
};
StudioProbe studio;

class CountingPlugin : public mujoco_ros::IPluginAdapter
{
public:
	const std::string &Name() const override { return name_; }
	const std::string &Type() const override { return name_; }
	bool Load(const mjModel *, mjData *, std::string &) override { return true; }
	void Passive(const mjModel *model, mjData *data) override
	{
		Record('P', 'L', data);
		RecordInStepTime(data);
		// Plugins add custom passive forces; Studio's mj_step must keep them.
		if (data != nullptr && model->nv > 0) {
			data->qfrc_passive[0] += kPassiveForce;
			plugin_counters.written_qfrc_passive0 = data->qfrc_passive[0];
			plugin_counters.passive_written       = true;
		}
		++plugin_counters.passive;
	}
	void Control(const mjModel *, mjData *data) override
	{
		Record('C', 'P', data);
		RecordInStepTime(data);
		++plugin_counters.control;
	}
	void LastStage(const mjModel *, mjData *data) override
	{
		Record('L', 'C', data);
		if (data != nullptr && sim_clock.last.load() != data->time) {
			++sim_clock.stale_at_last_stage;
		}
		if (plugin_counters.passive_written && data != nullptr) {
			plugin_counters.passive_written = false;
			++plugin_counters.passive_checked;
			if (data->qfrc_passive[0] != plugin_counters.written_qfrc_passive0) {
				++plugin_counters.passive_wiped;
			}
		}
		++plugin_counters.last_stage;
	}
	void Render(const mjModel *, mjData *, mjvScene *) override {}
	void Reset() override
	{
		if (plugin_counters.last_phase != 'L') {
			++plugin_counters.resets_mid_step;
		}
		++plugin_counters.resets;
	}
	void GeometryChanged(const mjModel *, mjData *, int) override {}
	mujoco_ros::PluginStat Statistics() const override { return { name_, name_ }; }

private:
	static void RecordInStepTime(const mjData *data)
	{
		if (data == nullptr) {
			return;
		}
		if (data->time < plugin_counters.last_in_step_time) {
			++plugin_counters.in_step_time_decreases;
		}
		plugin_counters.last_in_step_time = data->time;
	}

	static void Record(char phase, char expected_previous, mjData *data)
	{
		if (data == nullptr) {
			++plugin_counters.null_data;
		} else {
			plugin_counters.data.store(data);
		}
		if (plugin_counters.last_phase != expected_previous) {
			++plugin_counters.out_of_order;
		}
		plugin_counters.last_phase = phase;
	}

	std::string name_ = "studio_adapter_test.counting";
};

class CountingFactory : public mujoco_ros::IPluginAdapterFactory
{
public:
	std::vector<std::unique_ptr<mujoco_ros::IPluginAdapter>> CreateAdapters() override
	{
		std::vector<std::unique_ptr<mujoco_ros::IPluginAdapter>> adapters;
		adapters.push_back(std::make_unique<CountingPlugin>());
		return adapters;
	}
};

template <typename Pred>
bool WaitFor(Pred pred, std::chrono::milliseconds timeout = 10s)
{
	const auto deadline = Clock::now() + timeout;
	while (!pred()) {
		if (Clock::now() > deadline) {
			return false;
		}
		std::this_thread::sleep_for(1ms);
	}
	return true;
}

struct DriveResult
{
	// Core -> Studio pause, physics-lock work, manual steps, resume.
	bool started              = false;
	bool pause_accepted       = false;
	bool snapshot_paused      = false;
	bool studio_paused        = false;
	int steps_at_pause        = -1;
	int controls_at_pause     = -1;
	int passives_at_pause     = -1;
	int last_stages_at_pause  = -1;
	int steps_while_paused    = -1;
	int controls_while_paused = -1;
	int clock_pushes_at_pause = -1;
	int clock_while_paused    = -1;
	bool options_ok           = false;
	double options_timestep   = -1;
	bool step_accepted        = false;
	int steps_after_manual    = -1;
	int controls_after_manual = -1;
	bool resumed              = false;
	bool snapshot_running     = false;

	// Studio GUI -> Core pause mirror.
	bool gui_pause_mirrored         = false;
	bool gui_step_accepted          = false;
	int gui_steps                   = -1;
	int paused_samples_after_resume = -1;
	bool resumed_after_gui_pause    = false;

	// Stalled physics thread.
	bool core_lock_threw          = false;
	double core_lock_wait_s       = -1;
	bool backend_lock_threw       = false;
	bool abandoned_work_ran_later = true;

	// Per-step plugin contract, sampled before the model changes.
	int out_of_order    = -1;
	int null_data       = -1;
	int passive_checked = -1;
	int passive_wiped   = -1;
	bool same_data      = false;

	// Recompile requested through the adapter.
	bool recompile_rebound         = false;
	bool recompile_steps_continue  = false;
	std::uint64_t generation_delta = 0;

	// Sim time across state changes outside a step (rewind disabled).
	bool scrub_restored                 = false;
	double scrub_target_time            = -1;
	double clock_before_scrub           = -1;
	double clock_after_scrub            = -1;
	int clock_decreases_at_scrub        = -1;
	bool diverged_reset                 = false;
	double clock_before_reset           = -1;
	double clock_after_reset            = -1;
	int clock_decreases_at_reset        = -1;
	int in_step_time_decreases_at_reset = -1;
	double clock_before_reload          = -1;
	double clock_after_reload           = -1;

	// Failed Studio load.
	bool failed_load_replaced_model = false;
	bool options_after_failed_load  = false;
	double timestep_after_failed    = -1;
	double failed_load_wait_s       = -1;
	bool step_after_failed_load     = false;
};

double SecondsSince(Clock::time_point start)
{
	return std::chrono::duration<double>(Clock::now() - start).count();
}

// Plays a middleware thread: only talks to the Core (and, for the abandoned-work check, its backend).
DriveResult Drive(mujoco_ros::middleware::MiddlewareCore &core, mujoco_ros::studio::StudioControlBackend &backend,
                  mujoco_ros::studio::StudioAdapter &adapter)
{
	DriveResult r;
	if (!WaitFor([] { return studio.port.load() != nullptr && plugin_counters.control >= kStepsBeforeDriving; })) {
		return r;
	}
	r.started = true;

	r.pause_accepted        = core.TogglePaused(true, "", /*blocking=*/true);
	r.snapshot_paused       = !core.GetControlSnapshot().running;
	r.steps_at_pause        = studio.steps;
	r.controls_at_pause     = plugin_counters.control;
	r.passives_at_pause     = plugin_counters.passive;
	r.last_stages_at_pause  = plugin_counters.last_stage;
	r.clock_pushes_at_pause = sim_clock.pushes;
	std::this_thread::sleep_for(300ms);
	r.steps_while_paused    = studio.steps - r.steps_at_pause;
	r.controls_while_paused = plugin_counters.control - r.controls_at_pause;
	r.clock_while_paused    = sim_clock.pushes - r.clock_pushes_at_pause;
	r.studio_paused         = studio.paused;
	if (!r.pause_accepted) {
		return r;
	}

	const auto options = core.GetRuntimeOptions();
	r.options_ok       = options.ok();
	if (r.options_ok) {
		r.options_timestep = options.effective->timestep;
	}

	r.step_accepted         = core.Step(kManualSteps, /*blocking=*/true);
	r.steps_after_manual    = studio.steps - r.steps_at_pause;
	r.controls_after_manual = plugin_counters.control - r.controls_at_pause;

	core.TogglePaused(false);
	int steps_mark     = studio.steps;
	r.resumed          = WaitFor([&] { return studio.steps >= steps_mark + kStepsBeforeDriving; });
	r.snapshot_running = core.GetControlSnapshot().running;

	// The GUI pauses Studio; the Control API must follow and accept manual steps.
	studio.gui_pause_request = true;
	r.gui_pause_mirrored     = WaitFor([&] { return !core.GetControlSnapshot().running; }, 2s);
	steps_mark               = studio.steps;
	r.gui_step_accepted      = core.Step(1, /*blocking=*/true);
	r.gui_steps              = studio.steps - steps_mark;

	// A Core unpause queued while the port is still paused must not be reverted by the mirror.
	core.TogglePaused(false);
	r.paused_samples_after_resume = 0;
	const auto sample_until       = Clock::now() + 200ms;
	while (Clock::now() < sample_until) {
		r.paused_samples_after_resume += core.GetControlSnapshot().running ? 0 : 1;
	}
	steps_mark                = studio.steps;
	r.resumed_after_gui_pause = WaitFor([&] { return !studio.paused && studio.steps >= steps_mark + 1; }, 2s);

	// The physics thread stops running updates: physics-lock work must fail within a bound and never run later.
	studio.stall = true;
	if (WaitFor([] { return studio.stalled.load(); }, 2s)) {
		auto start = Clock::now();
		try {
			core.GetRuntimeOptions();
		} catch (const std::runtime_error &) {
			r.core_lock_threw = true;
		}
		r.core_lock_wait_s = SecondsSince(start);
		auto ran_later     = std::make_shared<std::atomic<bool>>(false);
		try {
			backend.ControlWithPhysicsLock([ran_later] { *ran_later = true; });
		} catch (const std::runtime_error &) {
			r.backend_lock_threw = true;
		}
		studio.stall          = false;
		const int update_mark = studio.updates;
		WaitFor([&] { return studio.updates >= update_mark + 50; });
		r.abandoned_work_ran_later = *ran_later;
	}
	studio.stall = false;

	r.out_of_order    = plugin_counters.out_of_order;
	r.null_data       = plugin_counters.null_data;
	r.passive_checked = plugin_counters.passive_checked;
	r.passive_wiped   = plugin_counters.passive_wiped;
	r.same_data       = plugin_counters.data.load() != nullptr && plugin_counters.data.load() == studio.data.load();

	// A requested recompile rebinds the plugins to a new Plugin Generation and stepping continues.
	const auto generation_mark = core.plugin_generation().value();
	adapter.RequestRecompile();
	r.recompile_rebound        = WaitFor([&] { return core.plugin_generation().value() > generation_mark; });
	r.generation_delta         = core.plugin_generation().value() - generation_mark;
	steps_mark                 = studio.steps;
	r.recompile_steps_continue = WaitFor([&] { return studio.steps >= steps_mark + kStepsBeforeDriving; });

	// A state restored outside a step must not take /clock back.
	studio.save_state = true;
	WaitFor([] { return !studio.save_state; });
	steps_mark = studio.steps;
	WaitFor([&] { return studio.steps >= steps_mark + kStepsBeforeDriving; });
	r.scrub_target_time  = studio.saved_time;
	r.clock_before_scrub = sim_clock.last;
	studio.restore_state = true;
	r.scrub_restored     = WaitFor([] { return studio.restored.load(); });
	steps_mark           = studio.steps;
	WaitFor([&] { return studio.steps >= steps_mark + kStepsBeforeDriving; });
	r.clock_after_scrub        = sim_clock.last;
	r.clock_decreases_at_scrub = sim_clock.decreases;

	// MuJoCo resets a diverged state inside mj_step: a reset keeps the time and resets the plugins.
	const int resets_mark = plugin_counters.resets;
	r.clock_before_reset  = sim_clock.last;
	studio.diverge        = true;
	r.diverged_reset      = WaitFor([&] { return plugin_counters.resets > resets_mark; });
	steps_mark            = studio.steps;
	WaitFor([&] { return studio.steps >= steps_mark + kStepsBeforeDriving; });
	r.clock_after_reset               = sim_clock.last;
	r.clock_decreases_at_reset        = sim_clock.decreases;
	r.in_step_time_decreases_at_reset = plugin_counters.in_step_time_decreases;

	// Studio fails to load a model: the Control API must keep answering within a bound, on the model Studio has now.
	r.clock_before_reload        = sim_clock.last;
	const int models_mark        = studio.models_loaded;
	studio.load_missing_model    = true;
	r.failed_load_replaced_model = WaitFor([&] { return studio.models_loaded > models_mark; });
	if (r.failed_load_replaced_model) {
		const auto start            = Clock::now();
		r.options_after_failed_load = WaitFor(
		    [&] {
			    const auto after_load = core.GetRuntimeOptions();
			    if (after_load.ok()) {
				    r.timestep_after_failed = after_load.effective->timestep;
			    }
			    return after_load.ok();
		    },
		    2s);
		r.failed_load_wait_s     = SecondsSince(start);
		r.step_after_failed_load = core.Step(1, /*blocking=*/true);
		r.clock_after_reload     = sim_clock.last;
	}
	return r;
}

TEST(StudioAdapter, CoreAndStudioShareRunStateAndPluginsRunInsideEachStep)
{
	ASSERT_EQ(setenv("HOME", TEST_STUDIO_HOME, 1), 0);

	mujoco_ros::studio::StudioControlBackend backend(/*eval_mode=*/false);
	mujoco_ros::middleware::MiddlewareCore core(backend);
	NoConfig no_config;
	core.AttachPorts(no_config, sim_clock);
	CountingFactory factory;
	core.AttachPluginFactory(factory);
	mujoco_ros::rendering::OffscreenHost offscreen(mujoco_ros::rendering::CreateDisabledRenderBackend());
	mujoco_ros::studio::StudioAdapter adapter(core, backend, offscreen, /*sim_time_rewind=*/false);

	ModelPlugin probe;
	probe.name              = "studio_adapter_test.probe";
	probe.post_model_loaded = [](ModelPlugin *, const mjModel *m, const char *) {
		studio.timestep = m->opt.timestep;
		++studio.models_loaded;
	};
	probe.get_model_to_load = [](ModelPlugin *, int *, char *, int, char *model_name,
	                             int model_name_size) -> const char * {
		if (!studio.load_missing_model.exchange(false)) {
			return nullptr;
		}
		std::strncpy(model_name, kMissingModel, model_name_size - 1);
		return model_name;
	};
	// Registered after the adapter, so these state changes land after the adapter's do_update and before the step.
	probe.do_update = [](ModelPlugin *, mjModel *m, mjData *d) {
		++studio.updates;
		if (studio.restore_state.exchange(false)) {
			mj_setState(m, d, studio.saved_state.data(), mjSTATE_INTEGRATION);
			mj_forward(m, d);
			studio.restored = true;
		}
		if (studio.diverge.exchange(false) && m->nv > 0) {
			d->qvel[0] = std::numeric_limits<mjtNum>::quiet_NaN();
		}
		if (studio.stall) {
			studio.stalled = true;
			// Self-limited so an unbounded Core wait shows up as a failed assertion rather than a hung test.
			const auto give_up = Clock::now() + kStallLimit;
			while (studio.stall && Clock::now() < give_up) {
				std::this_thread::sleep_for(1ms);
			}
			studio.stalled = false;
		}
		if (SimControl *port = studio.port.load()) {
			if (studio.gui_pause_request.exchange(false)) {
				port->SetPauseState(PauseState::kNormalPaused);
			}
			studio.paused = port->GetPauseState() == PauseState::kNormalPaused;
		}
		return false;
	};
	probe.post_step = [](ModelPlugin *, const mjModel *m, mjData *d) {
		studio.data.store(d);
		++studio.steps;
		if (studio.save_state) {
			studio.saved_state.resize(mj_stateSize(m, mjSTATE_INTEGRATION));
			mj_getState(m, d, studio.saved_state.data(), mjSTATE_INTEGRATION);
			studio.saved_time = d->time;
			studio.save_state = false;
		}
	};
	mujoco::studio::RegisterPlugin(probe);

	mujoco::studio::LauncherConfig config;
	config.window_width  = 320;
	config.window_height = 240;
	config.model_file    = TEST_MODEL_FILE;
	config.gfx_mode      = "opengl_headless";
	config.on_app_ready  = [&adapter](SimControl &port) {
      adapter.AttachSimControl(port);
      studio.port.store(&port);
	};

	DriveResult result;
	std::thread driver([&] {
		result = Drive(core, backend, adapter);
		// Studio's SDL window turns SIGINT into a regular quit, so LaunchStudio returns normally.
		kill(getpid(), SIGINT);
	});
	char arg0[]         = "studio_adapter_test";
	char *argv[]        = { arg0, nullptr };
	const int exit_code = mujoco::studio::LaunchStudio(1, argv, config);
	driver.join();
	adapter.Shutdown();
	ASSERT_EQ(exit_code, 0);

	ASSERT_TRUE(result.started) << "plugins never received Control callbacks";

	// Pause through the Core reaches Studio's own StepControl (the state the GUI shows).
	EXPECT_TRUE(result.pause_accepted);
	EXPECT_TRUE(result.snapshot_paused);
	EXPECT_TRUE(result.studio_paused);
	EXPECT_EQ(result.steps_while_paused, 0);
	EXPECT_EQ(result.controls_while_paused, 0);

	// Core physics-lock work runs on the physics thread against the live model.
	EXPECT_TRUE(result.options_ok);
	EXPECT_EQ(result.options_timestep, 0.001) << "pendulum_world.xml timestep";

	// Manual steps go through Studio's single-step path, one Control dispatch per step.
	EXPECT_TRUE(result.step_accepted);
	EXPECT_EQ(result.steps_after_manual, kManualSteps);
	EXPECT_EQ(result.controls_after_manual, kManualSteps);

	EXPECT_TRUE(result.resumed);
	EXPECT_TRUE(result.snapshot_running);

	// A GUI pause is the Control API's pause too, and a Core unpause is not reverted by the stale port state.
	EXPECT_TRUE(result.gui_pause_mirrored);
	EXPECT_TRUE(result.gui_step_accepted);
	EXPECT_EQ(result.gui_steps, 1);
	EXPECT_EQ(result.paused_samples_after_resume, 0);
	EXPECT_TRUE(result.resumed_after_gui_pause);

	// Waits on a stalled physics thread are bounded and the abandoned work never runs.
	EXPECT_TRUE(result.core_lock_threw);
	EXPECT_LT(result.core_lock_wait_s, std::chrono::duration<double>(kPhysicsWaitUpperBnd).count());
	EXPECT_TRUE(result.backend_lock_threw);
	EXPECT_FALSE(result.abandoned_work_ran_later);

	// Every Studio step dispatched Passive -> Control -> LastStage once, with Studio's live mjData, and a plugin's
	// qfrc_passive addition survived the step.
	EXPECT_EQ(result.controls_at_pause, result.steps_at_pause);
	EXPECT_EQ(result.passives_at_pause, result.steps_at_pause);
	EXPECT_EQ(result.last_stages_at_pause, result.steps_at_pause);
	// Each step pushes its sim time before LastStage; a paused Studio pushes none.
	EXPECT_EQ(result.clock_pushes_at_pause, result.steps_at_pause);
	EXPECT_EQ(result.clock_while_paused, 0);
	EXPECT_EQ(sim_clock.stale_at_last_stage, 0);
	EXPECT_EQ(result.null_data, 0);
	EXPECT_EQ(result.out_of_order, 0);
	EXPECT_TRUE(result.same_data);
	EXPECT_GT(result.passive_checked, 0);
	EXPECT_EQ(result.passive_wiped, 0);

	EXPECT_TRUE(result.recompile_rebound);
	EXPECT_EQ(result.generation_delta, 1u);
	EXPECT_TRUE(result.recompile_steps_continue);
	EXPECT_EQ(plugin_counters.out_of_order, 0);

	// With rewind disabled, a restored earlier state, a reset and a model reload all keep /clock moving forward.
	EXPECT_TRUE(result.scrub_restored);
	EXPECT_LT(result.scrub_target_time, result.clock_before_scrub) << "the restored state was not earlier";
	EXPECT_GT(result.clock_after_scrub, result.clock_before_scrub);
	EXPECT_EQ(result.clock_decreases_at_scrub, 0);
	EXPECT_TRUE(result.diverged_reset);
	EXPECT_GT(result.clock_after_reset, result.clock_before_reset);
	EXPECT_EQ(result.clock_decreases_at_reset, 0);
	// Plugins see the kept time inside the diverged step too, and are reset before they compute on the reset state.
	EXPECT_EQ(result.in_step_time_decreases_at_reset, 0);
	EXPECT_EQ(plugin_counters.resets_mid_step, 0);
	EXPECT_GT(result.clock_after_reload, result.clock_before_reload);
	EXPECT_EQ(sim_clock.decreases, 0);

	// Studio replaces a failed load with its empty model; the Core follows it instead of a stale model and answers
	// within a bound.
	EXPECT_TRUE(result.failed_load_replaced_model);
	EXPECT_TRUE(result.options_after_failed_load);
	EXPECT_EQ(result.timestep_after_failed, studio.timestep.load());
	EXPECT_NE(result.timestep_after_failed, 0.001);
	EXPECT_LT(result.failed_load_wait_s, std::chrono::duration<double>(kPhysicsWaitUpperBnd).count());
	EXPECT_TRUE(result.step_after_failed_load);
}

// Reset and reload are not wired on the Studio host yet; callers (plugins through PluginControlApi)
// get a refusal, not an exception.
TEST(StudioAdapter, PluginResetAndReloadRequestsAreRefusedWithoutThrowing)
{
	mujoco_ros::studio::StudioControlBackend backend(/*eval_mode=*/false);
	mujoco_ros::middleware::MiddlewareCore core(backend);

	bool accepted = true;
	EXPECT_NO_THROW(accepted = core.RequestReset());
	EXPECT_FALSE(accepted);
	accepted = true;
	EXPECT_NO_THROW(accepted = core.RequestReload());
	EXPECT_FALSE(accepted);
}

} // namespace
