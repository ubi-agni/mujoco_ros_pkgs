#include <gtest/gtest.h>

#include <mujoco/mujoco.h>
#include <mujoco_nexus/middleware/middleware_core.hpp>
#include <mujoco_nexus/model_edit_batch.hpp>
#include <mujoco_nexus/plugin_adapter.hpp>
#include <mujoco_nexus/rendering/render_backend_interface.hpp>
#include <mujoco_nexus/studio/studio_adapter.hpp>
#include <mujoco_nexus/studio/studio_control_backend.hpp>
#include <studio/launcher.h>
#include <studio/sim/model_holder.h>
#include <studio/sim/sim_control.h>
#include <studio/ux/mutation_guard.h>
#include <studio/ux/spec_editor.h>
#include <studio/ux/plugin.h>

#include <signal.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <optional>
#include <sstream>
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
	// Armature of kEditJoint's dof as the plugin's Passive sees it inside a step.
	std::atomic<double> passive_armature{ -1 };
	// Damping of kEditJoint's dof as Passive sees it: the first step after each Load (seeded there) and the latest.
	std::atomic<double> first_passive_damping{ -1 };
	std::atomic<double> passive_damping{ -1 };
	std::atomic<int> first_passive_damping_bad{ 0 };
	// Claimed DOF write window, as the plugin sees it from each callback.
	std::atomic<int> claim_ok{ 0 };
	std::atomic<int> claim_failed{ 0 };
	std::atomic<int> load_window_ok{ 0 };
	std::atomic<int> load_window_bad{ 0 };
	std::atomic<int> load_set_ok{ 0 };
	std::atomic<int> last_stage_window_ok{ 0 };
	std::atomic<int> last_stage_window_bad{ 0 };
	std::atomic<int> last_stage_set_ok{ 0 };
	std::atomic<int> last_stage_set_failed{ 0 };
	// Control/Passive must see a closed window and `set` must throw there.
	std::atomic<int> in_step_window_open{ 0 };
	std::atomic<int> in_step_set_blocked{ 0 };
	std::atomic<int> in_step_set_allowed{ 0 };
	// Physics thread only.
	mjtNum last_in_step_time     = -1;
	char last_phase              = 'L';
	mjtNum written_qfrc_passive0 = 0;
	bool passive_written         = false;
};
PluginCounters plugin_counters;

// Records the sim time pushed through the Core's time port (/clock in the ROS flavors).
struct RecordingClock final : mujoco_nexus::middleware::ITimePublisher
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

struct NoConfig final : mujoco_nexus::middleware::IConfigSource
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
	// Model edits: what the physics thread sees right after the adapter's do_update.
	std::atomic<double> armature_seen{ -1 };
	std::atomic<double> mass_diag_seen{ -1 };
	std::atomic<bool> pose_probe_armed{ false };
	std::atomic<double> pose_diff{ -1 }; // max |live end_link xpos - forwarded copy| on the apply update
	std::atomic<double> pose_qpos_offset{ -1 }; // |qpos - qpos0| of the edit joint on that update
	// Studio's UI thread holds the physics lock while it compiles or loads, so a batch submitted from those hooks is
	// guaranteed still queued when the new Model Generation lands.
	std::atomic<bool> submit_then_recompile{ false };
	std::atomic<bool> submit_in_load{ false };
	// Makes the spec uncompilable, then requests a recompile.
	std::atomic<bool> break_spec_then_recompile{ false };
	std::atomic<std::uint64_t> dropped_id{ 0 };
	std::atomic<bool> dropped_submitted{ false };
	std::atomic<std::uint64_t> reload_dropped_id{ 0 };
	std::atomic<bool> reload_dropped_submitted{ false };
	mujoco_nexus::middleware::MiddlewareCore *core = nullptr;
	mujoco_nexus::studio::StudioAdapter *adapter   = nullptr;
};
StudioProbe studio;

constexpr char kEditJoint[]          = "joint1";
constexpr double kPausedEditArmature = 0.7;

mujoco_nexus::ModelEditBatch ArmatureBatch(double value, const char *joint = kEditJoint)
{
	mujoco_nexus::ModelEditBatch batch;
	batch.joint_edits.push_back({ joint, mujoco_nexus::ModelEditField::kDofArmature, value });
	return batch;
}

// -1 when the model has no such joint (Studio's empty fallback model).
int EditDof(const mjModel *m)
{
	const int jnt = mj_name2id(m, mjOBJ_JOINT, kEditJoint);
	return jnt < 0 ? -1 : m->jnt_dofadr[jnt];
}

class CountingPlugin : public mujoco_nexus::IPluginAdapter
{
public:
	const std::string &Name() const override { return name_; }
	const std::string &Type() const override { return name_; }
	bool Load(const mjModel *model, mjData *, std::string &) override
	{
		if (studio.core == nullptr) {
			return true;
		}
		auto &core = *studio.core;
		core.dof_write_window() == mujoco_nexus::middleware::DofWriteWindowKind::kLoad ?
		    ++plugin_counters.load_window_ok :
		    ++plugin_counters.load_window_bad;
		// The empty fallback model Studio starts with has no joint to claim.
		if (EditDof(model) < 0) {
			return true;
		}
		try {
			claimed_ = core.ClaimDofParam(kEditJoint, mujoco_nexus::ModelEditField::kDofDamping);
			++plugin_counters.claim_ok;
			mujoco_nexus::DofParamWriter(core).set(claimed_, kLoadDamping);
			++plugin_counters.load_set_ok;
			first_step_pending_ = true;
		} catch (const std::exception &) {
			++plugin_counters.claim_failed;
		}
		return true;
	}
	void Passive(const mjModel *model, mjData *data) override
	{
		CheckWindowClosedInStep();
		Record('P', 'L', data);
		RecordInStepTime(data);
		if (const int dof = EditDof(model); dof >= 0) {
			plugin_counters.passive_armature = model->dof_armature[dof];
			plugin_counters.passive_damping  = model->dof_damping[dof];
			if (first_step_pending_) {
				first_step_pending_                   = false;
				plugin_counters.first_passive_damping = model->dof_damping[dof];
				// The first step after Load must see the Load seed; later steps the LastStage value.
				if (model->dof_damping[dof] != kLoadDamping) {
					++plugin_counters.first_passive_damping_bad;
				}
			}
		}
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
		CheckWindowClosedInStep();
		Record('C', 'P', data);
		RecordInStepTime(data);
		++plugin_counters.control;
	}
	void LastStage(const mjModel *, mjData *data) override
	{
		if (studio.core != nullptr) {
			auto &core = *studio.core;
			core.dof_write_window() == mujoco_nexus::middleware::DofWriteWindowKind::kLastStage ?
			    ++plugin_counters.last_stage_window_ok :
			    ++plugin_counters.last_stage_window_bad;
			if (claimed_.valid()) {
				try {
					mujoco_nexus::DofParamWriter(core).set(claimed_, kLastStageDamping);
					++plugin_counters.last_stage_set_ok;
				} catch (const std::exception &) {
					++plugin_counters.last_stage_set_failed;
				}
			}
		}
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
	mujoco_nexus::PluginStat Statistics() const override { return { name_, name_ }; }

private:
	void CheckWindowClosedInStep()
	{
		if (studio.core == nullptr) {
			return;
		}
		auto &core = *studio.core;
		if (core.dof_write_window() != mujoco_nexus::middleware::DofWriteWindowKind::kClosed) {
			++plugin_counters.in_step_window_open;
		}
		if (!claimed_.valid()) {
			return;
		}
		try {
			mujoco_nexus::DofParamWriter(core).set(claimed_, 0.1);
			++plugin_counters.in_step_set_allowed;
		} catch (const std::logic_error &) {
			++plugin_counters.in_step_set_blocked;
		}
	}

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

	static constexpr double kLoadDamping      = 0.37;
	static constexpr double kLastStageDamping = 0.11;
	std::string name_                         = "studio_adapter_test.counting";
	mujoco_nexus::DofParamHandle claimed_;
	bool first_step_pending_ = false;
};

class CountingFactory : public mujoco_nexus::IPluginAdapterFactory
{
public:
	std::vector<std::unique_ptr<mujoco_nexus::IPluginAdapter>> CreateAdapters() override
	{
		std::vector<std::unique_ptr<mujoco_nexus::IPluginAdapter>> adapters;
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

	// Plugin model edits.
	double submit_wait_s         = -1;
	bool running_edit_ok         = false;
	double running_edit_armature = -1;
	bool paused_edit_ok          = false;
	int paused_edit_steps        = -1;
	double paused_edit_armature  = -1;
	double paused_edit_mass_diag = -1;
	double paused_pose_diff      = -1;
	double paused_qpos_offset    = -1;
	bool unknown_joint_rejected  = false;
	std::string unknown_joint_reason;
	double armature_before_unknown = -1;
	double armature_after_unknown  = -1;
	bool first_step_edit_ok        = false;
	double first_step_armature     = -1;
	bool reset_happened            = false;
	double armature_after_reset    = -1;
	bool dropped_polled            = false;
	bool dropped_ok                = true;
	std::string dropped_reason;
	double armature_after_recompile = -1;
	bool reload_dropped_polled      = false;
	bool reload_dropped_ok          = true;
	std::string reload_dropped_reason;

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
	// A recompile that cannot compile keeps the model: no new Plugin Generation, no model load, stepping goes on.
	bool failed_recompile_attempted     = false;
	std::uint64_t generation_before_bad = 0;
	std::uint64_t generation_after_bad  = 0;
	int models_before_bad               = -1;
	int models_after_bad                = -1;
	bool steps_continue_after_bad       = false;
};

double SecondsSince(Clock::time_point start)
{
	return std::chrono::duration<double>(Clock::now() - start).count();
}

// Plays a middleware thread: only talks to the Core (and, for the abandoned-work check, its backend).
DriveResult Drive(mujoco_nexus::middleware::MiddlewareCore &core, mujoco_nexus::studio::StudioControlBackend &backend,
                  mujoco_nexus::studio::StudioAdapter &adapter)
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

	// Plugin model edits: a worker's submit never blocks on stepping; the batch lands between steps.
	{
		const auto poll = [&](mujoco_nexus::ModelEditBatchId id) {
			std::optional<mujoco_nexus::ModelEditBatchResult> out;
			WaitFor(
			    [&] {
				    out = core.PollModelEditBatch(id);
				    return out.has_value();
			    },
			    2s);
			return out;
		};
		const auto settle = [&] {
			const int mark = studio.updates;
			WaitFor([&] { return studio.updates >= mark + 3; }, 2s);
		};

		auto start            = Clock::now();
		const auto run_id     = core.SubmitModelEditBatch(ArmatureBatch(0.5));
		r.submit_wait_s       = SecondsSince(start);
		const auto run_result = poll(run_id);
		r.running_edit_ok     = run_result && run_result->ok;
		steps_mark            = studio.steps;
		WaitFor([&] { return studio.steps >= steps_mark + 3; });
		r.running_edit_armature = plugin_counters.passive_armature;

		// Paused: no step runs, yet the edit lands and the pose is recomputed (mass matrix includes armature).
		core.TogglePaused(true, "", /*blocking=*/true);
		steps_mark              = studio.steps;
		studio.pose_probe_armed = true;
		const auto paused_id    = core.SubmitModelEditBatch(ArmatureBatch(kPausedEditArmature));
		const auto paused_res   = poll(paused_id);
		r.paused_edit_ok        = paused_res && paused_res->ok;
		settle();
		r.paused_edit_steps     = studio.steps - steps_mark;
		r.paused_edit_armature  = studio.armature_seen;
		r.paused_edit_mass_diag = studio.mass_diag_seen;
		r.paused_pose_diff      = studio.pose_diff;
		r.paused_qpos_offset    = studio.pose_qpos_offset;

		r.armature_before_unknown = studio.armature_seen;
		const auto bad_res        = poll(core.SubmitModelEditBatch(ArmatureBatch(0.1, "no_such_joint")));
		settle();
		r.unknown_joint_rejected = bad_res && !bad_res->ok;
		r.unknown_joint_reason   = bad_res ? bad_res->reason : "";
		r.armature_after_unknown = studio.armature_seen;

		// A batch submitted while paused is in place for the first step that follows.
		const auto first_id = core.SubmitModelEditBatch(ArmatureBatch(0.9));
		core.Step(1, /*blocking=*/true);
		r.first_step_armature = plugin_counters.passive_armature;
		const auto first_res  = poll(first_id);
		r.first_step_edit_ok  = first_res && first_res->ok;

		// A data reset (diverged state) keeps the edits of the model.
		core.TogglePaused(false);
		const int reset_mark = plugin_counters.resets;
		studio.diverge       = true;
		r.reset_happened     = WaitFor([&] { return plugin_counters.resets > reset_mark; });
		steps_mark           = studio.steps;
		WaitFor([&] { return studio.steps >= steps_mark + kStepsBeforeDriving; });
		r.armature_after_reset = studio.armature_seen;
	}

	// A requested recompile rebinds the plugins to a new Plugin Generation and stepping continues.
	const auto generation_mark = core.plugin_generation().value();
	adapter.RequestRecompile();
	r.recompile_rebound        = WaitFor([&] { return core.plugin_generation().value() > generation_mark; });
	r.generation_delta         = core.plugin_generation().value() - generation_mark;
	steps_mark                 = studio.steps;
	r.recompile_steps_continue = WaitFor([&] { return studio.steps >= steps_mark + kStepsBeforeDriving; });

	// A batch still queued when the model is recompiled is dropped, and the edits of the old model die with it.
	studio.submit_then_recompile = true;
	WaitFor([&] { return studio.dropped_submitted.load(); }, 2s);
	if (studio.dropped_submitted) {
		std::optional<mujoco_nexus::ModelEditBatchResult> dropped;
		r.dropped_polled = WaitFor(
		    [&] {
			    dropped = core.PollModelEditBatch(studio.dropped_id);
			    return dropped.has_value();
		    },
		    2s);
		if (dropped) {
			r.dropped_ok     = dropped->ok;
			r.dropped_reason = dropped->reason;
		}
	}
	steps_mark = studio.steps;
	WaitFor([&] { return studio.steps >= steps_mark + kStepsBeforeDriving; });
	r.armature_after_recompile = studio.armature_seen;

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

	r.generation_before_bad          = core.plugin_generation().value();
	r.models_before_bad              = studio.models_loaded;
	studio.break_spec_then_recompile = true;
	r.failed_recompile_attempted     = WaitFor([] { return !studio.break_spec_then_recompile.load(); });
	steps_mark                       = studio.steps;
	r.steps_continue_after_bad       = WaitFor([&] { return studio.steps >= steps_mark + kStepsBeforeDriving; });
	r.generation_after_bad           = core.plugin_generation().value();
	r.models_after_bad               = studio.models_loaded;

	// Studio fails to load a model: the Control API must keep answering within a bound, on the model Studio has now.
	r.clock_before_reload        = sim_clock.last;
	const int models_mark        = studio.models_loaded;
	studio.submit_in_load        = true;
	studio.load_missing_model    = true;
	r.failed_load_replaced_model = WaitFor([&] { return studio.models_loaded > models_mark; });
	if (r.failed_load_replaced_model && studio.reload_dropped_submitted) {
		std::optional<mujoco_nexus::ModelEditBatchResult> dropped;
		r.reload_dropped_polled = WaitFor(
		    [&] {
			    dropped = core.PollModelEditBatch(studio.reload_dropped_id);
			    return dropped.has_value();
		    },
		    2s);
		if (dropped) {
			r.reload_dropped_ok     = dropped->ok;
			r.reload_dropped_reason = dropped->reason;
		}
	}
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

	// Heavy Studio/middleware objects are heap-allocated: a ~7KiB TestBody frame on ROS 1 One
	// reliably trips stack-canary at epilogue (ASAN-clean; -fno-stack-protector masks it).
	auto backend_holder = std::make_unique<mujoco_nexus::studio::StudioControlBackend>(/*eval_mode=*/false);
	auto &backend       = *backend_holder;
	auto core_holder    = std::make_unique<mujoco_nexus::middleware::MiddlewareCore>(backend);
	auto &core          = *core_holder;
	NoConfig no_config;
	core.AttachPorts(no_config, sim_clock);
	CountingFactory factory;
	core.AttachPluginFactory(factory);
	auto offscreen_holder =
	    std::make_unique<mujoco_nexus::rendering::OffscreenHost>(mujoco_nexus::rendering::CreateDisabledRenderBackend());
	auto &offscreen = *offscreen_holder;
	studio.core     = core_holder.get();
	struct ClearCore
	{
		~ClearCore() { studio.core = nullptr; }
	} clear_core;
	// Registered before the adapter's own spec editor, so a requested recompile lands in the same UI-thread pass
	// that submitted the batch.
	mujoco::studio::SpecEditorPlugin spec_probe;
	spec_probe.name        = "studio_adapter_test.spec_probe";
	spec_probe.pre_compile = [](mujoco::studio::SpecEditorPlugin *, mjSpec *spec, const mjModel *, const mjData *,
	                            const mjvCamera *) {
		if (studio.break_spec_then_recompile.exchange(false)) {
			// A mesh geom without a mesh does not compile.
			mjsGeom *bad = mjs_addGeom(mjs_findBody(spec, "world"), nullptr);
			bad->type    = mjGEOM_MESH;
			studio.adapter->RequestRecompile();
		}
		if (studio.submit_then_recompile.exchange(false)) {
			studio.dropped_id        = studio.core->SubmitModelEditBatch(ArmatureBatch(0.3));
			studio.dropped_submitted = true;
			studio.adapter->RequestRecompile();
		}
		return false;
	};
	mujoco::studio::RegisterPlugin(spec_probe);
	auto adapter_holder =
	    std::make_unique<mujoco_nexus::studio::StudioAdapter>(core, backend, offscreen, /*sim_time_rewind=*/false);
	auto &adapter  = *adapter_holder;
	studio.adapter = adapter_holder.get();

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
		if (studio.submit_in_load.exchange(false)) {
			studio.reload_dropped_id        = studio.core->SubmitModelEditBatch(ArmatureBatch(0.2));
			studio.reload_dropped_submitted = true;
		}
		std::strncpy(model_name, kMissingModel, model_name_size - 1);
		return model_name;
	};
	// Registered after the adapter, so these state changes land after the adapter's do_update and before the step.
	probe.do_update = [](ModelPlugin *, mjModel *m, mjData *d) {
		++studio.updates;
		if (const int dof = EditDof(m); dof >= 0) {
			studio.armature_seen = m->dof_armature[dof];
			std::vector<mjtNum> dense(static_cast<std::size_t>(m->nv) * m->nv);
			mj_fullM(m, d, dense.data());
			studio.mass_diag_seen = dense[static_cast<std::size_t>(dof) * m->nv + dof];
			// Armed while paused before the batch is submitted; the first update that sees the new armature is the
			// apply update. Compare the live pose-dependent xpos with a freshly forwarded copy.
			if (studio.pose_probe_armed && m->dof_armature[dof] == kPausedEditArmature) {
				const int body = mj_name2id(m, mjOBJ_BODY, "end_link");
				if (mjData *ref = mj_copyData(nullptr, m, d); ref != nullptr && body >= 0) {
					mj_forward(m, ref);
					double diff = 0;
					for (int i = 0; i < 3; ++i) {
						diff = std::max(diff, std::abs(static_cast<double>(d->xpos[3 * body + i] - ref->xpos[3 * body + i])));
					}
					studio.pose_diff = diff;
					mj_deleteData(ref);
				}
				double offset = 0;
				for (int i = 0; i < m->nq; ++i) {
					offset = std::max(offset, std::abs(static_cast<double>(d->qpos[i] - m->qpos0[i])));
				}
				studio.pose_qpos_offset = offset;
				studio.pose_probe_armed = false;
			}
		}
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

	std::atomic<bool> quit{ false };
	mujoco::studio::LauncherConfig config;
	config.window_width   = 320;
	config.window_height  = 240;
	config.model_file     = TEST_MODEL_FILE;
	config.gfx_mode       = "vulkan_software";
	config.handle_signals = false;
	config.quit_requested = [&quit] { return quit.load(); };
	config.on_app_ready   = [&adapter](SimControl &port) {
      adapter.AttachSimControl(port);
      studio.port.store(&port);
	};

	auto result_holder  = std::make_unique<DriveResult>();
	DriveResult &result = *result_holder;
	std::thread driver([&] {
		result = Drive(core, backend, adapter);
		quit.store(true);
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

	// Plugin model edits are applied between steps, also while paused, and a worker's submit does not block.
	EXPECT_LT(result.submit_wait_s, 0.2);
	EXPECT_TRUE(result.running_edit_ok);
	EXPECT_EQ(result.running_edit_armature, 0.5);
	EXPECT_TRUE(result.paused_edit_ok);
	EXPECT_EQ(result.paused_edit_steps, 0) << "the edit must not need a step";
	EXPECT_EQ(result.paused_edit_armature, 0.7);
	EXPECT_GE(result.paused_edit_mass_diag, 0.7);
	EXPECT_GT(result.paused_qpos_offset, 1e-6) << "pendulum must be away from qpos0 for the pose check to bite";
	EXPECT_GE(result.paused_pose_diff, 0.0) << "pose probe never ran on the apply update";
	EXPECT_LT(result.paused_pose_diff, 1e-9) << "paused kinematics were not recomputed (mj_forward) after the edit";
	EXPECT_TRUE(result.unknown_joint_rejected);
	EXPECT_NE(result.unknown_joint_reason.find("no_such_joint"), std::string::npos) << result.unknown_joint_reason;
	EXPECT_EQ(result.armature_after_unknown, result.armature_before_unknown);
	EXPECT_TRUE(result.first_step_edit_ok);
	EXPECT_EQ(result.first_step_armature, 0.9) << "the first step after a paused submit must see the edit";
	EXPECT_TRUE(result.reset_happened);
	EXPECT_EQ(result.armature_after_reset, 0.9) << "a data reset must keep model edits";
	EXPECT_TRUE(result.dropped_polled);
	EXPECT_FALSE(result.dropped_ok);
	EXPECT_NE(result.dropped_reason.find("generation"), std::string::npos) << result.dropped_reason;
	EXPECT_EQ(result.armature_after_recompile, 0.9)
	    << "applied edits are copied into the spec and survive; the dropped batch (0.3) does not";
	EXPECT_TRUE(result.reload_dropped_polled);
	EXPECT_FALSE(result.reload_dropped_ok);
	EXPECT_NE(result.reload_dropped_reason.find("generation"), std::string::npos) << result.reload_dropped_reason;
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
	// Claimed DOF params: Load (initial bind and recompile) and LastStage windows are open, Control/Passive never.
	EXPECT_GE(plugin_counters.claim_ok, 2);
	EXPECT_EQ(plugin_counters.claim_failed, 0);
	EXPECT_EQ(plugin_counters.load_window_bad, 0);
	EXPECT_GT(plugin_counters.load_window_ok, 0);
	EXPECT_EQ(plugin_counters.load_set_ok, plugin_counters.claim_ok);
	EXPECT_EQ(plugin_counters.last_stage_window_bad, 0);
	EXPECT_GT(plugin_counters.last_stage_window_ok, 0);
	EXPECT_GT(plugin_counters.last_stage_set_ok, 0);
	EXPECT_EQ(plugin_counters.last_stage_set_failed, 0);
	EXPECT_EQ(plugin_counters.in_step_window_open, 0);
	EXPECT_EQ(plugin_counters.in_step_set_allowed, 0);
	EXPECT_GT(plugin_counters.in_step_set_blocked, 0);
	// The Load seed reached the first step of every bind (initial and recompile); LastStage values reach the next ones.
	EXPECT_EQ(plugin_counters.first_passive_damping_bad, 0);
	EXPECT_EQ(plugin_counters.first_passive_damping, 0.37);
	EXPECT_EQ(plugin_counters.passive_damping, 0.11);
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

	// A failed in-place recompile skips PostCompile: the model stays, the Model Generation does not move.
	EXPECT_TRUE(result.failed_recompile_attempted);
	EXPECT_TRUE(result.steps_continue_after_bad);
	EXPECT_EQ(result.generation_after_bad, result.generation_before_bad);
	EXPECT_EQ(result.models_after_bad, result.models_before_bad);

	studio.adapter = nullptr;
	adapter_holder.reset();
	result_holder.reset();
	offscreen_holder.reset();
	core_holder.reset();
	backend_holder.reset();
}

// Without a running Studio there is nothing to reset or reload; callers (plugins through PluginControlApi)
// get a refusal, not an exception.
TEST(StudioAdapter, PluginResetAndReloadRequestsAreRefusedWithoutThrowing)
{
	mujoco_nexus::studio::StudioControlBackend backend(/*eval_mode=*/false);
	mujoco_nexus::middleware::MiddlewareCore core(backend);

	bool accepted = true;
	EXPECT_NO_THROW(accepted = core.RequestReset());
	EXPECT_FALSE(accepted);
	accepted = true;
	EXPECT_NO_THROW(accepted = core.RequestReload());
	EXPECT_FALSE(accepted);
}

constexpr char kFreeBodyXml[] = R"(
<mujoco>
  <worldbody>
    <body name="b" pos="0 0 1">
      <freejoint/>
      <geom size="0.1" mass="1"/>
    </body>
  </worldbody>
  <keyframe><key name="k"/></keyframe>
</mujoco>)";

struct ModelFixture
{
	mjSpec *spec   = nullptr;
	mjModel *model = nullptr;
	mjData *data   = nullptr;
	ModelFixture()
	{
		char err[200] = "";
		spec          = mj_parseXMLString(kFreeBodyXml, nullptr, err, sizeof(err));
		EXPECT_NE(spec, nullptr) << err;
		model = mj_compile(spec, nullptr);
		EXPECT_NE(model, nullptr);
		data = mj_makeData(model);
	}
	~ModelFixture()
	{
		mj_deleteData(data);
		mj_deleteModel(model);
		mj_deleteSpec(spec);
	}
};

mjvPerturb PullBodyAside(const mjModel *m, const mjData *d)
{
	mjvPerturb pert;
	mjv_defaultPerturb(&pert);
	pert.select    = mj_name2id(m, mjOBJ_BODY, "b");
	pert.active    = mjPERT_TRANSLATE;
	pert.scale     = 1;
	pert.localmass = 1; // force is scale * localmass * displacement
	mju_copy3(pert.refpos, d->xpos + 3 * pert.select);
	pert.refpos[0] += 1;
	mju_copy3(pert.refselpos, pert.refpos);
	return pert;
}

TEST(ViewerMutationGate, PerturbForceReachesSimOnlyWithGrantedGuard)
{
	ModelFixture f;
	mj_forward(f.model, f.data);
	mjvPerturb pert = PullBodyAside(f.model, f.data);

	for (const mujoco::studio::MutationGuard &deny :
	     { mujoco::studio::MutationGuard{}, mujoco::studio::MutationGuard([] { return false; }) }) {
		mjv_applyPerturbForce(f.model, f.data, &pert); // dirty state a denied call must clear
		mjvPerturb denied = pert;
		mujoco::studio::ApplyViewerPerturb(deny, f.model, f.data, &denied, /*paused=*/false);
		for (int i = 0; i < 6 * f.model->nbody; ++i) {
			EXPECT_EQ(f.data->xfrc_applied[i], 0) << "denied perturb must not leave a force, index " << i;
		}
		EXPECT_EQ(denied.active, 0) << "denied drag is dropped";
	}

	mjvPerturb granted = pert;
	mujoco::studio::ApplyViewerPerturb([] { return true; }, f.model, f.data, &granted, /*paused=*/false);
	EXPECT_NE(f.data->xfrc_applied[6 * pert.select], 0) << "granted perturb applies force";
}

TEST(ViewerMutationGate, PausedPerturbMovesPoseOnlyWithGrantedGuard)
{
	ModelFixture f;
	mj_forward(f.model, f.data);
	const mjtNum before = f.data->qpos[0];
	mjvPerturb pert     = PullBodyAside(f.model, f.data);

	mujoco::studio::ApplyViewerPerturb([] { return false; }, f.model, f.data, &pert, /*paused=*/true);
	EXPECT_EQ(f.data->qpos[0], before);

	pert = PullBodyAside(f.model, f.data);
	mujoco::studio::ApplyViewerPerturb([] { return true; }, f.model, f.data, &pert, /*paused=*/true);
	EXPECT_NE(f.data->qpos[0], before);
}

TEST(ViewerMutationGate, SharedModelOptionAndVisualWritesAreRevertedWhenDenied)
{
	ModelFixture f;
	const mjtNum timestep = f.model->opt.timestep;
	const float fovy      = f.model->vis.global.fovy;
	const mjtNum spec_dt  = f.spec->option.timestep;
	auto edit             = [&] {
      f.model->opt.timestep    = timestep * 2;
      f.model->vis.global.fovy = fovy + 10;
      f.spec->option.timestep  = spec_dt * 2;
	};

	mujoco::studio::GuardSharedModelWrites(mujoco::studio::MutationGuard{}, f.model, f.spec, edit);
	EXPECT_EQ(f.model->opt.timestep, timestep);
	EXPECT_EQ(f.model->vis.global.fovy, fovy);
	EXPECT_EQ(f.spec->option.timestep, spec_dt);

	mujoco::studio::GuardSharedModelWrites([] { return true; }, f.model, f.spec, edit);
	EXPECT_EQ(f.model->opt.timestep, timestep * 2);
	EXPECT_EQ(f.model->vis.global.fovy, fovy + 10);
	EXPECT_EQ(f.spec->option.timestep, spec_dt * 2);
}

TEST(ViewerMutationGate, SpecEditorCommitIsDroppedWithoutGrantedGuard)
{
	ModelFixture f;
	for (const bool granted : { false, true }) {
		mujoco::studio::SpecEditor editor;
		if (granted) {
			editor.SetMutationGuard([] { return true; });
		}
		editor.Reset(*f.spec);
		mjsBody *body = mjs_findBody(editor.GetActiveSpec(), "b");
		ASSERT_NE(body, nullptr);
		editor.SetActiveElement(body->element);
		editor.CommitChanges(body->element);
		EXPECT_EQ(editor.CanUndo(), granted) << "commit recorded only when the guard allows it";
	}
}

TEST(ViewerMutationGate, HostGuardDeniesAsSoonAsNativeViewerIsNotActive)
{
	mujoco_nexus::studio::StudioControlBackend backend(/*eval_mode=*/false);
	mujoco_nexus::middleware::MiddlewareCore core(backend);
	NoConfig no_config;
	core.AttachPorts(no_config, sim_clock);
	CountingFactory factory;
	core.AttachPluginFactory(factory);
	mujoco_nexus::rendering::OffscreenHost offscreen(mujoco_nexus::rendering::CreateDisabledRenderBackend());
	mujoco_nexus::studio::StudioAdapter adapter(core, backend, offscreen, /*sim_time_rewind=*/false);
	auto guard = adapter.ViewerMutationGuard(adapter.NativeViewerId());

	EXPECT_TRUE(guard()) << "the in-process viewer starts Active";

	// Another native viewer takes the vacant slot first; the original is then Passive and must be denied.
	auto &viewers = adapter.Viewers();
	ASSERT_TRUE(viewers.Unregister(adapter.NativeViewerId()));
	EXPECT_FALSE(guard()) << "missing lease fails closed";
	constexpr mujoco_nexus::studio::ViewerConnectionId kOther = 2;
	ASSERT_EQ(viewers.Register(kOther, mujoco_nexus::studio::ViewerKind::Native),
	          mujoco_nexus::studio::ViewerRole::Active);
	ASSERT_EQ(viewers.Register(adapter.NativeViewerId(), mujoco_nexus::studio::ViewerKind::Native),
	          mujoco_nexus::studio::ViewerRole::Passive);
	EXPECT_FALSE(guard()) << "Passive cannot mutate";
}

TEST(ViewerMutationGate, KeyframeSaveWritesSharedModelOnlyWithGrantedGuard)
{
	ModelFixture f;
	ASSERT_EQ(f.model->nkey, 1);
	const mjtNum stored = f.model->key_qpos[2];
	f.data->qpos[2]     = stored + 1;

	EXPECT_FALSE(mujoco::studio::SaveKeyframeIfAllowed(mujoco::studio::MutationGuard{}, f.model, f.data, 0));
	EXPECT_FALSE(mujoco::studio::SaveKeyframeIfAllowed([] { return false; }, f.model, f.data, 0));
	EXPECT_EQ(f.model->key_qpos[2], stored);

	EXPECT_TRUE(mujoco::studio::SaveKeyframeIfAllowed(mujoco::studio::AllowAllMutations(), f.model, f.data, 0));
	EXPECT_EQ(f.model->key_qpos[2], stored + 1);
}

// The viewer may lose Active between making a request and the host applying it.
TEST(ViewerMutationGate, QueuedRequestsAreCheckedAgainWhenApplied)
{
	bool granted                        = true;
	mujoco::studio::MutationGuard guard = [&granted] { return granted; };

	bool flag = true;
	std::optional<std::string> load{ "model.xml" };
	granted = false;
	EXPECT_FALSE(mujoco::studio::TakeIfAllowed(guard, flag));
	EXPECT_FALSE(flag) << "denied request is dropped, not replayed on a later grant";
	EXPECT_FALSE(mujoco::studio::TakeIfAllowed(guard, load).has_value());
	EXPECT_FALSE(load.has_value());
	granted = true;
	EXPECT_FALSE(mujoco::studio::TakeIfAllowed(guard, flag));
	EXPECT_FALSE(mujoco::studio::TakeIfAllowed(guard, load).has_value());

	flag = true;
	load = "model.xml";
	EXPECT_TRUE(mujoco::studio::TakeIfAllowed(guard, flag));
	EXPECT_EQ(mujoco::studio::TakeIfAllowed(guard, load).value_or(""), "model.xml");

	flag = true;
	EXPECT_FALSE(mujoco::studio::TakeIfAllowed(mujoco::studio::MutationGuard{}, flag)) << "unset guard denies";
}

TEST(ViewerRoleUi, TakeControlIsOfferedOnlyToPassiveViewerOnVacantSlot)
{
	using mujoco::studio::CanTakeControl;
	using mujoco::studio::ViewerRoleStatus;
	EXPECT_TRUE(CanTakeControl({ .active = false, .slot_vacant = true }));
	EXPECT_FALSE(CanTakeControl({ .active = false, .slot_vacant = false })) << "occupied slot: nothing to take";
	EXPECT_FALSE(CanTakeControl({ .active = true, .slot_vacant = false }));
	EXPECT_FALSE(CanTakeControl({ .active = true, .slot_vacant = true })) << "already Active";
	EXPECT_FALSE(CanTakeControl(ViewerRoleStatus{})) << "unknown status offers nothing";
	EXPECT_STREQ(mujoco::studio::RoleLabel({ .active = true }), "Active");
	EXPECT_STREQ(mujoco::studio::RoleLabel({}), "Passive");
}

TEST(ViewerRoleUi, AttemptRechecksStatusAndRecordsLoudRejection)
{
	using mujoco::studio::AttemptTakeControl;
	mujoco::studio::TakeControlNotice notice;
	int asked = 0;
	auto take = [&asked] {
		++asked;
		return true;
	};

	// Stale button press: the slot was taken since the last frame. The host must not even be asked.
	EXPECT_FALSE(AttemptTakeControl([] { return mujoco::studio::ViewerRoleStatus{ false, false }; }, take, notice));
	EXPECT_EQ(asked, 0);
	EXPECT_NE(notice.message.find("rejected"), std::string::npos);

	// Host refuses despite a vacant-looking slot (lost race).
	notice.message.clear();
	EXPECT_FALSE(AttemptTakeControl([] { return mujoco::studio::ViewerRoleStatus{ false, true }; }, [] { return false; },
	                                notice));
	EXPECT_NE(notice.message.find("rejected"), std::string::npos);

	EXPECT_FALSE(AttemptTakeControl({}, take, notice)) << "no role provider fails closed";
	EXPECT_EQ(asked, 0);

	EXPECT_TRUE(AttemptTakeControl([] { return mujoco::studio::ViewerRoleStatus{ false, true }; }, take, notice));
	EXPECT_EQ(asked, 1);
	EXPECT_TRUE(notice.message.empty());
}

TEST(ViewerRoleUi, HostReflectsRoleAndTakeControlOnlyWhenVacant)
{
	mujoco_nexus::studio::StudioControlBackend backend(/*eval_mode=*/false);
	mujoco_nexus::middleware::MiddlewareCore core(backend);
	NoConfig no_config;
	core.AttachPorts(no_config, sim_clock);
	CountingFactory factory;
	core.AttachPluginFactory(factory);
	mujoco_nexus::rendering::OffscreenHost offscreen(mujoco_nexus::rendering::CreateDisabledRenderBackend());
	mujoco_nexus::studio::StudioAdapter adapter(core, backend, offscreen, /*sim_time_rewind=*/false);
	auto &viewers = adapter.Viewers();

	auto status = adapter.ViewerRoleStatus(adapter.NativeViewerId());
	EXPECT_TRUE(status.active);
	EXPECT_FALSE(status.slot_vacant);
	EXPECT_FALSE(adapter.NativeViewerTakeControl()) << "Active holder cannot re-take";

	// Active leaves; the slot is vacant but nobody is promoted.
	ASSERT_TRUE(viewers.Unregister(adapter.NativeViewerId()));
	status = adapter.ViewerRoleStatus(adapter.NativeViewerId());
	EXPECT_FALSE(status.active);
	EXPECT_TRUE(status.slot_vacant);

	// Another native viewer registers while the slot is occupied: this one is Passive and cannot take control.
	constexpr mujoco_nexus::studio::ViewerConnectionId kOther = 2;
	ASSERT_EQ(viewers.Register(kOther, mujoco_nexus::studio::ViewerKind::Native),
	          mujoco_nexus::studio::ViewerRole::Active);
	ASSERT_EQ(viewers.Register(adapter.NativeViewerId(), mujoco_nexus::studio::ViewerKind::Native),
	          mujoco_nexus::studio::ViewerRole::Passive);
	status = adapter.ViewerRoleStatus(adapter.NativeViewerId());
	EXPECT_FALSE(status.active);
	EXPECT_FALSE(status.slot_vacant);
	EXPECT_FALSE(adapter.NativeViewerTakeControl()) << "occupied slot: denied, no steal";
	EXPECT_FALSE(adapter.ViewerMutationGuard(adapter.NativeViewerId())());

	// The holder leaves: the vacant slot can now be taken, and the mutation guard follows.
	ASSERT_TRUE(viewers.Unregister(kOther));
	EXPECT_TRUE(mujoco::studio::CanTakeControl(adapter.ViewerRoleStatus(adapter.NativeViewerId())));
	EXPECT_TRUE(adapter.NativeViewerTakeControl());
	status = adapter.ViewerRoleStatus(adapter.NativeViewerId());
	EXPECT_TRUE(status.active);
	EXPECT_TRUE(adapter.ViewerMutationGuard(adapter.NativeViewerId())());
}

TEST(ViewerRoleUi, TakeControlIsAlsoOfferedWhereTheHostLetsTheViewerStealIt)
{
	using mujoco::studio::CanTakeControl;
	using mujoco::studio::ViewerRoleStatus;
	EXPECT_TRUE(CanTakeControl({ .active = false, .slot_vacant = false, .slot_stealable = true }));
	EXPECT_FALSE(CanTakeControl({ .active = true, .slot_vacant = false, .slot_stealable = true })) << "already Active";
	EXPECT_FALSE(CanTakeControl({ .active = false, .slot_vacant = false, .slot_stealable = false }));
	mujoco::studio::TakeControlNotice notice;
	EXPECT_TRUE(mujoco::studio::AttemptTakeControl(
	    [] { return ViewerRoleStatus{ .active = false, .slot_vacant = false, .slot_stealable = true }; },
	    [] { return true; }, notice));
	EXPECT_TRUE(notice.message.empty());
}

// The production adapter: Web Active allowed (the default), no Web viewers registered by the test itself.
struct DefaultAdapterFixture
{
	static constexpr mujoco_nexus::studio::ViewerConnectionId kUi = 7;

	mujoco_nexus::studio::StudioControlBackend backend{ /*eval_mode=*/false };
	mujoco_nexus::middleware::MiddlewareCore core{ backend };
	NoConfig no_config;
	CountingFactory factory;
	mujoco_nexus::rendering::OffscreenHost offscreen{ mujoco_nexus::rendering::CreateDisabledRenderBackend() };
	std::optional<mujoco_nexus::studio::StudioAdapter> adapter;

	DefaultAdapterFixture()
	{
		core.AttachPorts(no_config, sim_clock);
		core.AttachPluginFactory(factory);
		adapter.emplace(core, backend, offscreen, /*sim_time_rewind=*/false);
	}
};

// Core use case: a remote-only (headless) server. The launcher reports no native UI, so the native viewer must
// not hold Active forever: the first browser UI claim becomes Active.
TEST(ViewerRegistryPolicy, HeadlessHostLeavesTheSlotToTheFirstWebUi)
{
	using mujoco_nexus::studio::ActiveSlotState;
	using mujoco_nexus::studio::ViewerKind;
	using mujoco_nexus::studio::ViewerRole;
	DefaultAdapterFixture f;
	auto &adapter = *f.adapter;
	ASSERT_TRUE(adapter.ViewerRoleStatus(adapter.NativeViewerId()).active) << "Active until the launcher says otherwise";

	adapter.NativeUiSettled(/*visible=*/false);
	EXPECT_EQ(adapter.Viewers().ActiveSlot(), ActiveSlotState::Vacant);
	EXPECT_FALSE(adapter.Viewers().Role(adapter.NativeViewerId()).has_value());
	EXPECT_FALSE(adapter.ViewerMutationGuard(adapter.NativeViewerId())()) << "a headless native viewer never mutates";
	EXPECT_FALSE(adapter.NativeViewerTakeControl()) << "no UI, and nothing for a vanished native viewer to take";

	EXPECT_EQ(adapter.Viewers().Register(f.kUi, ViewerKind::Web), ViewerRole::Active) << "first /ui claim";
	EXPECT_TRUE(adapter.ViewerMutationGuard(f.kUi)());
	EXPECT_TRUE(adapter.ViewerRoleStatus(f.kUi).active);
	EXPECT_EQ(adapter.Viewers().ActiveKind(), std::optional<ViewerKind>(ViewerKind::Web));
}

TEST(ViewerRegistryPolicy, VisibleNativeKeepsActiveAndFirstWebUiStaysPassive)
{
	using mujoco_nexus::studio::ViewerKind;
	using mujoco_nexus::studio::ViewerRole;
	DefaultAdapterFixture f;
	auto &adapter = *f.adapter;
	adapter.NativeUiSettled(/*visible=*/true);

	EXPECT_TRUE(adapter.ViewerRoleStatus(adapter.NativeViewerId()).active);
	EXPECT_TRUE(adapter.ViewerMutationGuard(adapter.NativeViewerId())());
	EXPECT_EQ(adapter.Viewers().Register(f.kUi, ViewerKind::Web), ViewerRole::Passive);
	EXPECT_FALSE(adapter.Viewers().TryStealControl(f.kUi)) << "Web never steals Native";
	EXPECT_FALSE(adapter.ViewerRoleStatus(f.kUi).slot_stealable) << "the Web viewer's UI offers no steal";
}

TEST(ViewerRegistryPolicy, NativeTakeControlStealsFromActiveWebButNotFromNative)
{
	using mujoco_nexus::studio::ViewerKind;
	using mujoco_nexus::studio::ViewerRole;
	DefaultAdapterFixture f;
	auto &adapter = *f.adapter;
	auto &viewers = adapter.Viewers();

	// A Web viewer holds Active while the native window is Passive.
	adapter.NativeUiSettled(/*visible=*/false);
	ASSERT_EQ(viewers.Register(f.kUi, ViewerKind::Web), ViewerRole::Active);
	ASSERT_EQ(viewers.Register(adapter.NativeViewerId(), ViewerKind::Native), ViewerRole::Passive);

	auto status = adapter.ViewerRoleStatus(adapter.NativeViewerId());
	EXPECT_FALSE(status.active);
	EXPECT_FALSE(status.slot_vacant);
	EXPECT_TRUE(status.slot_stealable);
	EXPECT_TRUE(mujoco::studio::CanTakeControl(status));
	EXPECT_FALSE(adapter.ViewerMutationGuard(adapter.NativeViewerId())());

	EXPECT_TRUE(adapter.NativeViewerTakeControl()) << "Native over Web";
	EXPECT_TRUE(adapter.ViewerRoleStatus(adapter.NativeViewerId()).active);
	EXPECT_TRUE(adapter.ViewerMutationGuard(adapter.NativeViewerId())());
	EXPECT_EQ(viewers.Role(f.kUi), std::optional<ViewerRole>(ViewerRole::Passive)) << "demoted, still registered";
	EXPECT_FALSE(adapter.ViewerMutationGuard(f.kUi)());
	EXPECT_FALSE(adapter.NativeViewerTakeControl()) << "already Active";
	EXPECT_FALSE(adapter.ViewerRoleStatus(adapter.NativeViewerId()).slot_stealable);
}

TEST(ViewerRegistryPolicy, NativeCannotStealFromAnotherNative)
{
	using mujoco_nexus::studio::ViewerKind;
	using mujoco_nexus::studio::ViewerRole;
	DefaultAdapterFixture f;
	auto &adapter = *f.adapter;
	auto &viewers = adapter.Viewers();
	ASSERT_TRUE(viewers.Unregister(adapter.NativeViewerId()));
	constexpr mujoco_nexus::studio::ViewerConnectionId kOther = 2;
	ASSERT_EQ(viewers.Register(kOther, ViewerKind::Native), ViewerRole::Active);
	ASSERT_EQ(viewers.Register(adapter.NativeViewerId(), ViewerKind::Native), ViewerRole::Passive);

	EXPECT_FALSE(adapter.ViewerRoleStatus(adapter.NativeViewerId()).slot_stealable);
	EXPECT_FALSE(adapter.NativeViewerTakeControl());
	EXPECT_EQ(viewers.Role(kOther), std::optional<ViewerRole>(ViewerRole::Active));
}

struct WebViewerAdapterFixture
{
	static constexpr mujoco_nexus::studio::ViewerConnectionId kWeb = 7;

	mujoco_nexus::studio::StudioControlBackend backend{ /*eval_mode=*/false };
	mujoco_nexus::middleware::MiddlewareCore core{ backend };
	NoConfig no_config;
	CountingFactory factory;
	mujoco_nexus::rendering::OffscreenHost offscreen{ mujoco_nexus::rendering::CreateDisabledRenderBackend() };
	std::optional<mujoco_nexus::studio::StudioAdapter> adapter;

	WebViewerAdapterFixture()
	{
		core.AttachPorts(no_config, sim_clock);
		core.AttachPluginFactory(factory);
		// These tests cover the Passive-only Web mode; Web Active is tested through the registry and the listener.
		adapter.emplace(core, backend, offscreen, /*sim_time_rewind=*/false, /*allow_web_active=*/false);
	}
};

TEST(ViewerMutationGate, WebGuardDeniesWhileNativeActive)
{
	WebViewerAdapterFixture f;
	auto &adapter = *f.adapter;
	ASSERT_EQ(adapter.Viewers().Register(f.kWeb, mujoco_nexus::studio::ViewerKind::Web),
	          mujoco_nexus::studio::ViewerRole::Passive);
	auto web_guard = adapter.ViewerMutationGuard(f.kWeb);
	EXPECT_TRUE(adapter.ViewerMutationGuard(adapter.NativeViewerId())()) << "the native viewer holds Active";
	EXPECT_FALSE(web_guard()) << "the Web viewer's own lease decides, not the native one";
	EXPECT_FALSE(adapter.ViewerMutationGuard(99)()) << "an unregistered id fails closed";
}

TEST(ViewerMutationGate, WebGuardDeniesWhileSlotVacant)
{
	WebViewerAdapterFixture f;
	auto &adapter = *f.adapter;
	ASSERT_EQ(adapter.Viewers().Register(f.kWeb, mujoco_nexus::studio::ViewerKind::Web),
	          mujoco_nexus::studio::ViewerRole::Passive);
	ASSERT_TRUE(adapter.Viewers().Unregister(adapter.NativeViewerId()));
	auto web_guard = adapter.ViewerMutationGuard(f.kWeb);
	EXPECT_FALSE(web_guard());
	EXPECT_FALSE(adapter.Viewers().TryTakeControl(f.kWeb)) << "Web viewers stay Passive";
	EXPECT_FALSE(web_guard());
}

TEST(ViewerMutationGate, DefaultAdapterLetsWebHoldActive)
{
	mujoco_nexus::studio::StudioControlBackend backend(/*eval_mode=*/false);
	mujoco_nexus::middleware::MiddlewareCore core(backend);
	NoConfig no_config;
	core.AttachPorts(no_config, sim_clock);
	CountingFactory factory;
	core.AttachPluginFactory(factory);
	mujoco_nexus::rendering::OffscreenHost offscreen(mujoco_nexus::rendering::CreateDisabledRenderBackend());
	mujoco_nexus::studio::StudioAdapter adapter(core, backend, offscreen, /*sim_time_rewind=*/false);
	constexpr mujoco_nexus::studio::ViewerConnectionId kWeb = 7;
	ASSERT_EQ(adapter.Viewers().Register(kWeb, mujoco_nexus::studio::ViewerKind::Web),
	          mujoco_nexus::studio::ViewerRole::Passive)
	    << "joining never displaces the native Active viewer";
	EXPECT_FALSE(adapter.Viewers().TryStealControl(kWeb)) << "Web never steals Native";

	ASSERT_TRUE(adapter.Viewers().Unregister(adapter.NativeViewerId()));
	EXPECT_TRUE(adapter.Viewers().TryTakeControl(kWeb));
	EXPECT_TRUE(adapter.ViewerMutationGuard(kWeb)());
	EXPECT_TRUE(adapter.ViewerRoleStatus(kWeb).active);
}

TEST(ViewerRoleUi, WebRoleIsPassive)
{
	WebViewerAdapterFixture f;
	auto &adapter = *f.adapter;
	ASSERT_EQ(adapter.Viewers().Register(f.kWeb, mujoco_nexus::studio::ViewerKind::Web),
	          mujoco_nexus::studio::ViewerRole::Passive);
	auto status = adapter.ViewerRoleStatus(f.kWeb);
	EXPECT_FALSE(status.active);
	EXPECT_FALSE(status.slot_vacant);
	EXPECT_TRUE(adapter.ViewerRoleStatus(adapter.NativeViewerId()).active);

	ASSERT_TRUE(adapter.Viewers().Unregister(adapter.NativeViewerId()));
	status = adapter.ViewerRoleStatus(f.kWeb);
	EXPECT_FALSE(status.active);
	EXPECT_TRUE(status.slot_vacant);
	EXPECT_FALSE(adapter.ViewerRoleStatus(99).active) << "an unknown id reads as Passive";
}

TEST(ViewerMutationGate, NativeGuardUnchanged)
{
	std::vector<std::string> logs;
	mujoco_nexus::studio::StudioControlBackend backend(/*eval_mode=*/false,
	                                                   [&](const std::string &msg) { logs.push_back(msg); });
	mujoco_nexus::middleware::MiddlewareCore core(backend);
	NoConfig no_config;
	core.AttachPorts(no_config, sim_clock);
	CountingFactory factory;
	core.AttachPluginFactory(factory);
	mujoco_nexus::rendering::OffscreenHost offscreen(mujoco_nexus::rendering::CreateDisabledRenderBackend());
	mujoco_nexus::studio::StudioAdapter adapter(core, backend, offscreen, /*sim_time_rewind=*/false,
	                                            /*allow_web_active=*/false);
	constexpr mujoco_nexus::studio::ViewerConnectionId kWeb = 7;
	ASSERT_EQ(adapter.Viewers().Register(kWeb, mujoco_nexus::studio::ViewerKind::Web),
	          mujoco_nexus::studio::ViewerRole::Passive);

	auto native_guard = adapter.ViewerMutationGuard(adapter.NativeViewerId());
	auto web_guard    = adapter.ViewerMutationGuard(kWeb);
	EXPECT_TRUE(native_guard());
	EXPECT_FALSE(web_guard());
	EXPECT_FALSE(web_guard());
	EXPECT_TRUE(logs.empty()) << "Web denials do not touch the native breadcrumb";

	ASSERT_TRUE(adapter.Viewers().Unregister(adapter.NativeViewerId()));
	EXPECT_FALSE(native_guard());
	EXPECT_FALSE(native_guard());
	EXPECT_EQ(std::count(logs.begin(), logs.end(), "Active lease denied for native viewer"), 1);
	ASSERT_EQ(adapter.Viewers().Register(adapter.NativeViewerId(), mujoco_nexus::studio::ViewerKind::Native),
	          mujoco_nexus::studio::ViewerRole::Active);
	EXPECT_TRUE(native_guard());
}

TEST(ViewerRoleUi, AppWiresRoleBarAndDisablesActiveOnlyWidgets)
{
	std::ifstream in(TEST_STUDIO_APP_SOURCE);
	ASSERT_TRUE(in.good());
	std::stringstream ss;
	ss << in.rdbuf();
	const std::string src = ss.str();
	auto count            = [&](const std::string &needle) {
      int n = 0;
      for (auto pos = src.find(needle); pos != std::string::npos; pos = src.find(needle, pos + 1)) {
         ++n;
      }
      return n;
	};
	EXPECT_EQ(count("ViewerRoleGui(ctx);"), 1);
	EXPECT_EQ(count("AttemptTakeControl(ctx.role, ctx.take_control"), 1);
	// Gated GUI sections that call MutationAllowed (same sites as AppRoutesSharedWritesThroughGateHelpers).
	EXPECT_EQ(count("BeginDisabled(!MutationAllowed(ctx.may_mutate))"), 16);
}

// Passive viewers must not edit the shared vis options (geom groups, render flags, label/frame) that Active /state
// follows. App needs GL, so pin that each editor sits between a MutationAllowed BeginDisabled and EndDisabled.
TEST(ViewerRoleUi, PassiveCannotChangeGeomGroupOrRenderFlags)
{
	std::ifstream in(TEST_STUDIO_APP_SOURCE);
	ASSERT_TRUE(in.good()) << TEST_STUDIO_APP_SOURCE;
	std::stringstream ss;
	ss << in.rdbuf();
	const std::string src  = ss.str();
	const std::string gate = "ImGui::BeginDisabled(!MutationAllowed(ctx.may_mutate));";
	auto gated             = [&](const std::string &call) {
      const auto at = src.find(call);
      if (at == std::string::npos) {
         return false;
      }
      const auto begin = src.rfind(gate, at);
      const auto end   = src.find("ImGui::EndDisabled();", at);
      if (begin == std::string::npos || end == std::string::npos) {
         return false;
      }
      // No other EndDisabled between the gate and the call: the gate still encloses it.
      return src.find("ImGui::EndDisabled();", begin) > at;
	};
	EXPECT_TRUE(gated("RenderingGui(model(), ctx.vis_options, ctx.render_flags")) << "render flags";
	EXPECT_TRUE(gated("GroupsGui(model(), ctx.vis_options")) << "geom groups";
	EXPECT_TRUE(gated("ctx.vis_options->label = n;")) << "label";
	EXPECT_TRUE(gated("ctx.vis_options->frame = n;")) << "frame";
	EXPECT_TRUE(gated("LabelSelectionGui(ctx.vis_options)")) << "toolbar label";
	EXPECT_TRUE(gated("FrameSelectionGui(ctx.vis_options)")) << "toolbar frame";
	EXPECT_FALSE(gated("ctx.camera_idx = SetCamera(")) << "free/tumble camera selection stays per-viewer";

	// Hotkeys: HandleKeyboardEvents must install the Passive restore guard before the first vis hotkey, and the
	// guard must be keyed on MutationAllowed(ctx.may_mutate).
	const auto fn = src.find("void App::HandleKeyboardEvents(");
	ASSERT_NE(fn, std::string::npos);
	const auto guard   = src.find("viz_restore(ctx);", fn);
	const auto first_f = src.find("ctx.vis_options->frame = (", fn);
	const auto first_t = src.find("ToggleFlag(ctx.vis_options->", fn);
	const auto first_w = src.find("ToggleFlag(ctx.render_flags", fn);
	ASSERT_NE(guard, std::string::npos) << "vis hotkeys need the Passive restore guard";
	EXPECT_LT(guard, first_f);
	EXPECT_LT(guard, first_t);
	EXPECT_LT(guard, first_w);
	const auto dtor = src.find("~VizRestore()", fn);
	ASSERT_NE(dtor, std::string::npos);
	const auto dtor_gate = src.find("if (!MutationAllowed(ctx.may_mutate))", dtor);
	EXPECT_LT(dtor_gate, guard) << "restore is conditioned on MutationAllowed";
	// Free-cam keys must remain outside the restore (they do not write vis options).
	EXPECT_NE(src.find("MoveCameraWithKeys(model(), ctx.camera", fn), std::string::npos);
}

// App needs a GL context, so its call sites cannot run here: pin that they go through the gate helpers.
TEST(ViewerMutationGate, AppRoutesSharedWritesThroughGateHelpers)
{
	std::ifstream in(TEST_STUDIO_APP_SOURCE);
	ASSERT_TRUE(in.good()) << TEST_STUDIO_APP_SOURCE;
	std::stringstream ss;
	ss << in.rdbuf();
	const std::string src = ss.str();
	auto count            = [&](const std::string &needle) {
      int n = 0;
      for (auto pos = src.find(needle); pos != std::string::npos; pos = src.find(needle, pos + 1)) {
         ++n;
      }
      return n;
	};
	EXPECT_EQ(count(" mj_setKeyframe("), 0) << "keyframe writes must use SaveKeyframeIfAllowed";
	EXPECT_EQ(count("SaveKeyframeIfAllowed("), 2);
	// Each queued request is applied under the guard of the viewer that made it (native or an Active Web viewer).
	EXPECT_EQ(count("TakeIfAllowed(pending_reload_guard_, pending_reload_)"), 1);
	EXPECT_EQ(count("TakeIfAllowed(pending_load_guard_, pending_load_)"), 1);
	EXPECT_EQ(count("TakeIfAllowed(recompile_spec_guard_, recompile_spec_)"), 1);
	EXPECT_EQ(count("TakeIfAllowed(may_mutate_"), 0) << "no queued request is judged by the native viewer's guard";
	EXPECT_EQ(count("ApplyViewerPerturb(guard, model(), data(), pert"), 1) << "one apply site for the Active perturb";
	EXPECT_EQ(count("ApplyViewerPerturb(may_mutate_"), 0) << "the native guard must not judge another viewer's perturb";
	EXPECT_EQ(count("mjv_applyPerturb"), 0) << "perturb must go through ApplyViewerPerturb";
	EXPECT_EQ(count("GuardSharedModelWrites(ctx.may_mutate"), 2);
	EXPECT_EQ(count("GuardSharedDataWrites(ctx.may_mutate"), 3) << "Joints/Controls/State must be host-guarded";
	EXPECT_EQ(count("RunIfAllowed(ctx.may_mutate"), 2) << "viewer reset and keyframe selection must be gated";
	EXPECT_EQ(count("ImGui::BeginDisabled(!MutationAllowed(ctx.may_mutate))"), 16) << "gated GUI sections";
	EXPECT_EQ(count("MutationAllowed(may_mutate_)"), 0) << "UI sites read the guard of the viewer being drawn";
	EXPECT_EQ(count("ResetPhysics();"), 6)
	    << "only LoadKeyframe API, autoreset, ViewerReset, SelectKeyframe and the embedder's SimControl reset hook may "
	       "call it raw";
	EXPECT_EQ(count("pending_sim_reload_ = std::move(done)"), 1) << "the embedder's reload is the one ungated reload";
	EXPECT_EQ(count("LoadHistoryFrame(sim_history_"), 1);
}

// The launcher is the only place that publishes the Active viewer's perturb to physics, and it needs a window and a
// Web port to run: pin its three publication points (park before a Web context is replaced, per-iteration publish,
// unpublish before the Web context is destroyed). The runtime behavior is covered by studio_viewer_ui_context_test.
TEST(ViewerMutationGate, LauncherPublishesActivePerturbSourceAtEveryContextBoundary)
{
	std::ifstream in(TEST_STUDIO_LAUNCHER_SOURCE);
	ASSERT_TRUE(in.good()) << TEST_STUDIO_LAUNCHER_SOURCE;
	std::stringstream ss;
	ss << in.rdbuf();
	const std::string src = ss.str();
	auto count            = [&](const std::string &needle) {
      int n = 0;
      for (auto pos = src.find(needle); pos != std::string::npos; pos = src.find(needle, pos + 1)) {
         ++n;
      }
      return n;
	};
	EXPECT_EQ(count("app.SetActivePerturbContext(&app.native_ui_context());"), 1) << "park before web_ctx is replaced";
	EXPECT_EQ(count("app.SetActivePerturbContext(active);"), 1) << "per-iteration publish of the resolved Active";
	EXPECT_EQ(count("app.SetActivePerturbContext(nullptr);"), 1) << "unpublish before web_ctx is destroyed";
}

// Dear ImGui is private to libmujoco_studio, so whether the Console's host controls were drawn in a Web frame is not
// observable from here: pin them native-only, and the SpecEditor / GuiPlugin windows to the native viewer or an
// Active Web viewer (the runtime behavior is covered by studio_viewer_ui_context_test).
TEST(ViewerMutationGate, AppDrawsHostWindowsForNativeAndActiveWebOnly)
{
	std::ifstream in(TEST_STUDIO_APP_SOURCE);
	ASSERT_TRUE(in.good()) << TEST_STUDIO_APP_SOURCE;
	std::stringstream ss;
	ss << in.rdbuf();
	const std::string src = ss.str();
	auto count            = [&](const std::string &needle) {
      int n = 0;
      for (auto pos = src.find(needle); pos != std::string::npos; pos = src.find(needle, pos + 1)) {
         ++n;
      }
      return n;
	};
	EXPECT_EQ(count("SpecEditorGui(ctx);"), 1) << "one site draws the SpecEditor window";
	EXPECT_EQ(count("if (host_tooling && ctx.editor_panel) {"), 1) << "SpecEditor: native or Active Web only";
	EXPECT_EQ(count("const bool host_tooling = native || IsActiveWeb(ctx);"), 2) << "BuildUi and MainMenuGui";
	EXPECT_EQ(count("HostOnlyGui(native);"), 1);
	EXPECT_EQ(count("spec_editor_.SetMutationGuard(ctx.may_mutate);"), 1) << "the SpecEditor asks the drawing viewer";
	EXPECT_EQ(count("Console::Get().WindowGui(/*host_controls=*/native);"), 1);
}

// Dear ImGui is private to libmujoco_studio: pin that Plugins items live in MainMenuGui's single
// menu. HostOnlyGui used to open BeginMainMenuBar per Filament/GuiPlugin (duplicate menus) and also
// hardcode Filament beside the registered GuiPlugin of the same name.
TEST(StudioPluginsMenu, SinglePluginsMenuOwnsFilamentAndGuiPlugins)
{
	std::ifstream in(TEST_STUDIO_APP_SOURCE);
	ASSERT_TRUE(in.good()) << TEST_STUDIO_APP_SOURCE;
	std::stringstream ss;
	ss << in.rdbuf();
	const std::string src = ss.str();
	auto count            = [&](const std::string &needle) {
      int n = 0;
      for (auto pos = src.find(needle); pos != std::string::npos; pos = src.find(needle, pos + 1)) {
         ++n;
      }
      return n;
	};
	EXPECT_EQ(count("BeginMainMenuBar()"), 1) << "only MainMenuGui opens the menu bar";
	EXPECT_EQ(count("BeginMenu(\"Plugins\")"), 1) << "one Plugins menu; HostOnlyGui must not open more";
	EXPECT_EQ(count("filament_editor"), 0) << "Filament is the GuiPlugin, not a hardcoded App toggle";
	EXPECT_NE(src.find("if (host_tooling && ImGui::BeginMenu(\"Plugins\"))"), std::string::npos);
	EXPECT_NE(src.find("ForEachPlugin<GuiPlugin>"), std::string::npos);
}

// Pin ADR-0012 collision-group hide and onscreen GPU overlap (WaitForPendingGpuWork before Sync).
TEST(StudioDisplayDefaults, AppHidesGeomGroup2AndWaitsBeforeSceneSync)
{
	std::ifstream in(TEST_STUDIO_APP_SOURCE);
	ASSERT_TRUE(in.good()) << TEST_STUDIO_APP_SOURCE;
	std::stringstream ss;
	ss << in.rdbuf();
	const std::string src = ss.str();
	EXPECT_NE(src.find("vis_options_.geomgroup[2] = 0"), std::string::npos)
	    << "native App vis options must hide collision group 2 after mjv_defaultOption";
	EXPECT_NE(src.find("WaitForPendingGpuWork()"), std::string::npos)
	    << "onscreen frames stay in flight; wait before ModelScene::Sync";
	const auto wait_pos = src.find("WaitForPendingGpuWork()");
	const auto sync_pos = src.find("model_scene_->Sync(");
	ASSERT_NE(wait_pos, std::string::npos);
	ASSERT_NE(sync_pos, std::string::npos);
	EXPECT_LT(wait_pos, sync_pos);
}

TEST(ViewerMutationGate, DeniedDataWritesAreRevertedOnRealMjData)
{
	char err[200] = "";
	mjSpec *spec =
	    mj_parseXMLString("<mujoco><worldbody><body><joint name='j' type='hinge'/><geom size='.1'/></body></worldbody>"
	                      "<actuator><motor joint='j'/></actuator></mujoco>",
	                      nullptr, err, sizeof(err));
	ASSERT_NE(spec, nullptr) << err;
	mjModel *m = mj_compile(spec, nullptr);
	ASSERT_NE(m, nullptr);
	mjData *d = mj_makeData(m);
	std::vector<mjtNum> st(mj_stateSize(m, mjSTATE_INTEGRATION));
	mj_getState(m, d, st.data(), mjSTATE_INTEGRATION);

	auto write = [&] {
		d->ctrl[0]             = 0.7;
		d->qpos[0]             = 0.3;
		std::vector<mjtNum> s2 = st;
		s2[1]                  = 0.9; // qpos slot after time
		mj_setState(m, d, s2.data(), mjSTATE_INTEGRATION);
		d->ctrl[0] = 0.7;
	};
	EXPECT_FALSE(mujoco::studio::GuardSharedDataWrites([] { return false; }, m, d, write));
	EXPECT_EQ(d->ctrl[0], 0.0);
	EXPECT_EQ(d->qpos[0], 0.0);
	EXPECT_FALSE(mujoco::studio::GuardSharedDataWrites(mujoco::studio::MutationGuard{}, m, d, write));
	EXPECT_EQ(d->ctrl[0], 0.0);
	EXPECT_TRUE(mujoco::studio::GuardSharedDataWrites(mujoco::studio::AllowAllMutations(), m, d, write));
	EXPECT_EQ(d->ctrl[0], 0.7);

	int ran = 0;
	EXPECT_FALSE(mujoco::studio::RunIfAllowed([] { return false; }, "t", [&] { ++ran; }));
	EXPECT_EQ(ran, 0);
	EXPECT_TRUE(mujoco::studio::RunIfAllowed(mujoco::studio::AllowAllMutations(), "t", [&] { ++ran; }));
	EXPECT_EQ(ran, 1);
	mj_deleteData(d);
	mj_deleteModel(m);
	mj_deleteSpec(spec);
}

TEST(StudioBreadcrumbs, ControlLogDebugForwardsWhenSetAndStaysSilentWhenUnset)
{
	mujoco_nexus::studio::StudioControlBackend silent(/*eval_mode=*/false);
	EXPECT_NO_THROW(silent.ControlLogDebug("ignored"));

	std::vector<std::string> logs;
	mujoco_nexus::studio::StudioControlBackend backend(/*eval_mode=*/false,
	                                                   [&](const std::string &msg) { logs.push_back(msg); });
	backend.ControlLogDebug("hello");
	backend.ControlLogDebug("world");
	ASSERT_EQ(logs.size(), 2u);
	EXPECT_EQ(logs[0], "hello");
	EXPECT_EQ(logs[1], "world");
}

TEST(StudioBreadcrumbs, ActiveLeaseAndLoadRebindAreEdgeTriggered)
{
	std::vector<std::string> logs;
	mujoco_nexus::studio::StudioControlBackend backend(
	    /*eval_mode=*/false, [&](const std::string &msg) { logs.push_back(msg); });
	mujoco_nexus::middleware::MiddlewareCore core(backend);
	NoConfig no_config;
	core.AttachPorts(no_config, sim_clock);
	CountingFactory factory;
	core.AttachPluginFactory(factory);
	mujoco_nexus::rendering::OffscreenHost offscreen(mujoco_nexus::rendering::CreateDisabledRenderBackend());
	mujoco_nexus::studio::StudioAdapter adapter(core, backend, offscreen, /*sim_time_rewind=*/false);

	auto guard = adapter.ViewerMutationGuard(adapter.NativeViewerId());
	EXPECT_TRUE(guard());
	ASSERT_TRUE(adapter.Viewers().Unregister(adapter.NativeViewerId()));
	EXPECT_FALSE(guard());
	EXPECT_FALSE(guard());
	EXPECT_FALSE(guard());
	ASSERT_EQ(std::count(logs.begin(), logs.end(), "Active lease denied for native viewer"), 1);

	// Occupied Active slot: Passive re-registration cannot steal; take-control is denied.
	constexpr mujoco_nexus::studio::ViewerConnectionId kOther = 2;
	ASSERT_EQ(adapter.Viewers().Register(kOther, mujoco_nexus::studio::ViewerKind::Native),
	          mujoco_nexus::studio::ViewerRole::Active);
	ASSERT_EQ(adapter.Viewers().Register(adapter.NativeViewerId(), mujoco_nexus::studio::ViewerKind::Native),
	          mujoco_nexus::studio::ViewerRole::Passive);
	logs.clear();
	EXPECT_FALSE(adapter.NativeViewerTakeControl());
	EXPECT_EQ(logs.size(), 1u);
	EXPECT_EQ(logs[0], "Active lease take-control denied for native viewer");

	ASSERT_TRUE(adapter.Viewers().Unregister(kOther));
	logs.clear();
	EXPECT_TRUE(adapter.NativeViewerTakeControl());
	EXPECT_EQ(logs.size(), 1u);
	EXPECT_EQ(logs[0], "Active lease granted to native viewer");

	char err[200] = "";
	mjSpec *spec =
	    mj_parseXMLString("<mujoco><worldbody><body><joint name='joint1'/><geom size='.1'/></body></worldbody></mujoco>",
	                      nullptr, err, sizeof(err));
	ASSERT_NE(spec, nullptr) << err;
	mjModel *model = mj_compile(spec, nullptr);
	ASSERT_NE(model, nullptr);
	mjData *data = mj_makeData(model);
	ASSERT_NE(data, nullptr);

	logs.clear();
	bool invoked_load = false;
	mujoco::studio::ForEachPlugin<ModelPlugin>([&](ModelPlugin *plugin) {
		if (plugin->name == nullptr || std::string(plugin->name) != "mujoco_ros.middleware") {
			return;
		}
		ASSERT_NE(plugin->post_model_loaded, nullptr);
		plugin->post_model_loaded(plugin, model, "breadcrumb.xml");
		invoked_load = true;
	});
	ASSERT_TRUE(invoked_load);
	ASSERT_EQ(logs.size(), 1u);
	EXPECT_EQ(logs[0], "Model loaded: generation=1");

	bool invoked_update = false;
	mujoco::studio::ForEachPlugin<ModelPlugin>([&](ModelPlugin *plugin) {
		if (plugin->name == nullptr || std::string(plugin->name) != "mujoco_ros.middleware") {
			return;
		}
		ASSERT_NE(plugin->do_update, nullptr);
		plugin->do_update(plugin, model, data);
		invoked_update = true;
	});
	ASSERT_TRUE(invoked_update);
	ASSERT_EQ(logs.size(), 2u);
	EXPECT_EQ(logs[1], "Plugins rebound: generation=1, adapters=1, failures=0");

	mj_deleteData(data);
	mj_deleteModel(model);
	mj_deleteSpec(spec);
	adapter.Shutdown();
}

constexpr char kCopyBackXml[] = R"(<mujoco><worldbody><body name="b"><joint type="hinge"/>
<geom size="0.1" mass="1"/></body></worldbody></mujoco>)";

TEST(StudioControlBackend, CopyBackCarriesEditedModelIntoSpecOnlyAfterAnEdit)
{
	char error[256] = "";
	mjSpec *spec    = mj_parseXMLString(kCopyBackXml, nullptr, error, sizeof(error));
	ASSERT_NE(spec, nullptr) << error;
	mjModel *model = mj_compile(spec, nullptr);
	ASSERT_NE(model, nullptr);
	mjsBody *body = mjs_findBody(spec, "b");
	ASSERT_NE(body, nullptr);
	const mjtNum edited_spec_mass = 7.0;
	body->mass                    = edited_spec_mass;

	mujoco_nexus::studio::StudioControlBackend backend(/*eval_mode=*/false);
	backend.OnModelBound(model);
	backend.SetRecompileSpec(spec);

	// No live edit: the SpecEditor's pending spec value must survive.
	model->body_mass[1] = 3.0;
	backend.ControlCopyBackToSpec();
	EXPECT_EQ(body->mass, edited_spec_mass);

	backend.OnModelEdited();
	backend.ControlCopyBackToSpec();
	EXPECT_EQ(body->mass, 3.0);

	mj_deleteModel(model);
	mj_deleteSpec(spec);
}

TEST(StudioControlBackend, CopyBackWithEditedModelAndNoSpecThrows)
{
	mujoco_nexus::studio::StudioControlBackend backend(/*eval_mode=*/false);
	mjSpec *spec = mj_parseXMLString(kCopyBackXml, nullptr, nullptr, 0);
	ASSERT_NE(spec, nullptr);
	mjModel *model = mj_compile(spec, nullptr);
	ASSERT_NE(model, nullptr);
	backend.OnModelBound(model);
	backend.OnModelEdited();

	EXPECT_THROW(backend.ControlCopyBackToSpec(), std::runtime_error);

	mj_deleteModel(model);
	mj_deleteSpec(spec);
}

TEST(StudioControlBackend, PhysicsCallbackReentrancyFailsLoud)
{
	mujoco_nexus::studio::StudioControlBackend backend(/*eval_mode=*/false);
	{
		mujoco_nexus::studio::StudioControlBackend::PhysicsScope scope;
		EXPECT_THROW(backend.ControlHoldPhysics([] {}), std::logic_error);
		EXPECT_THROW(backend.ControlApplyDataEdits([](mjModel *, mjData *) {}), std::logic_error);
		EXPECT_THROW(backend.ControlApplyModelEdits([](mjModel *, mjData *) {}), std::logic_error);
	}
	EXPECT_THROW(backend.ControlEditLive([](mjModel *, mjData *) {}, false), std::logic_error);
}

TEST(StudioControlBackend, HostlessResetReloadAndEditFailLoud)
{
	mujoco_nexus::studio::StudioControlBackend backend(/*eval_mode=*/false);
	try {
		backend.ControlRequestReset();
		FAIL() << "expected logic_error without host";
	} catch (const std::logic_error &e) {
		EXPECT_NE(std::string(e.what()).find("Reset needs a running Studio host"), std::string::npos) << e.what();
	}
	try {
		backend.ControlRequestReload();
		FAIL() << "expected logic_error without host";
	} catch (const std::logic_error &e) {
		EXPECT_NE(std::string(e.what()).find("Reload needs a running Studio host"), std::string::npos) << e.what();
	}
	try {
		backend.ControlEditSpec({});
		FAIL() << "expected invalid_argument for null edit";
	} catch (const std::invalid_argument &e) {
		EXPECT_NE(std::string(e.what()).find("A spec edit needs an edit function"), std::string::npos) << e.what();
	}
	try {
		backend.ControlSetRealTimeFactor(-1.0);
		FAIL() << "expected invalid_argument for negative real-time factor";
	} catch (const std::invalid_argument &e) {
		EXPECT_NE(std::string(e.what()).find("Real-time factor must be >= 0"), std::string::npos) << e.what();
	}
	try {
		backend.ControlSetRealTimeFactor(std::numeric_limits<double>::infinity());
		FAIL() << "expected invalid_argument for infinite real-time factor";
	} catch (const std::invalid_argument &e) {
		EXPECT_NE(std::string(e.what()).find("Real-time factor must be >= 0"), std::string::npos) << e.what();
	}
	{
		mujoco_nexus::studio::StudioControlBackend::PhysicsScope scope;
		try {
			backend.ControlEditLive([](mjModel *, mjData *) {}, false);
			FAIL() << "expected runtime_error without bound model";
		} catch (const std::runtime_error &e) {
			EXPECT_NE(std::string(e.what()).find("Studio has no bound model right now"), std::string::npos) << e.what();
		}
	}
}

TEST(StudioControlBackend, ReloadWorldFromPathBadInputsFailLoud)
{
	mujoco_nexus::studio::StudioControlBackend backend(/*eval_mode=*/false);
	try {
		backend.ControlRequestReloadWorldFromPath("/nonexistent/studio_world.xml", std::nullopt);
		FAIL() << "expected invalid_argument for missing world file";
	} catch (const std::invalid_argument &e) {
		EXPECT_NE(std::string(e.what()).find("Reload world needs the path of an existing world file"), std::string::npos)
		    << e.what();
	}

	namespace fs = std::filesystem;
	auto dir     = fs::temp_directory_path() / "studio_reload_world_bad";
	fs::create_directories(dir);
	const auto world = dir / "world.xml";
	std::ofstream(world) << "<mujoco/>";

	mujoco_nexus::WorldPlacement zero_quat;
	zero_quat.pos  = { 0, 0, 0 };
	zero_quat.quat = { 0, 0, 0, 0 };
	try {
		backend.ControlRequestReloadWorldFromPath(world.string(), zero_quat);
		FAIL() << "expected invalid_argument for zero quaternion";
	} catch (const std::invalid_argument &e) {
		EXPECT_NE(std::string(e.what()).find("zero quaternion"), std::string::npos) << e.what();
	}

	mujoco_nexus::WorldPlacement nan_pos;
	nan_pos.pos  = { std::numeric_limits<mjtNum>::quiet_NaN(), 0, 0 };
	nan_pos.quat = { 1, 0, 0, 0 };
	try {
		backend.ControlRequestReloadWorldFromPath(world.string(), nan_pos);
		FAIL() << "expected invalid_argument for non-finite position";
	} catch (const std::invalid_argument &e) {
		EXPECT_NE(std::string(e.what()).find("placement position must be finite"), std::string::npos) << e.what();
	}

	mujoco_nexus::WorldPlacement ok;
	ok.pos  = { 0, 0, 0 };
	ok.quat = { 1, 0, 0, 0 };
	try {
		backend.ControlRequestReloadWorldFromPath(world.string(), ok);
		FAIL() << "expected logic_error without description bundle session";
	} catch (const std::logic_error &e) {
		EXPECT_NE(std::string(e.what()).find("needs a description bundle session"), std::string::npos) << e.what();
	}
}

// A spec edit that cannot compile: mesh geom without a mesh.
TEST(StudioRecompile, RecompileModelFailureKeepsPriorModel)
{
	mjSpec *spec = mj_parseXMLString(kCopyBackXml, nullptr, nullptr, 0);
	ASSERT_NE(spec, nullptr);
	auto holder = mujoco::studio::ModelHolder::FromSpec(spec);
	ASSERT_TRUE(holder->ok());
	mjModel *model_before = holder->model();
	mjData *data_before   = holder->data();
	const int nbody       = model_before->nbody;

	mjsBody *body = mjs_findBody(spec, "b");
	ASSERT_NE(body, nullptr);
	mjsGeom *bad = mjs_addGeom(body, nullptr);
	bad->type    = mjGEOM_MESH;

	EXPECT_FALSE(holder->Recompile());
	EXPECT_EQ(holder->model(), model_before);
	EXPECT_EQ(holder->data(), data_before);
	ASSERT_NE(holder->model(), nullptr);
	EXPECT_EQ(holder->model()->nbody, nbody);
	EXPECT_FALSE(holder->error().empty());
	mj_forward(holder->model(), holder->data());
}

TEST(StudioRecompile, RecompileModelSuccessSwapsInRecompiledModel)
{
	mjSpec *spec = mj_parseXMLString(kCopyBackXml, nullptr, nullptr, 0);
	ASSERT_NE(spec, nullptr);
	auto holder = mujoco::studio::ModelHolder::FromSpec(spec);
	ASSERT_TRUE(holder->ok());
	holder->data()->qpos[0] = 0.25;

	mjsBody *extra = mjs_addBody(mjs_findBody(spec, "world"), nullptr);
	mjs_setName(extra->element, "extra");

	ASSERT_TRUE(holder->Recompile());
	ASSERT_TRUE(holder->ok());
	ASSERT_NE(holder->model(), nullptr);
	ASSERT_NE(holder->data(), nullptr);
	EXPECT_EQ(holder->model()->nbody, 3);
	EXPECT_EQ(holder->data()->qpos[0], 0.25) << "state survives the recompile";
	mj_forward(holder->model(), holder->data());
}

} // namespace
