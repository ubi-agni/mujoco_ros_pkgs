#pragma once

#include <mujoco_nexus/middleware/detail/i_control_backend.hpp>
#include <mujoco_nexus/simulation_control_state.hpp>
#include <mujoco_nexus/studio/initial_load.hpp>

#include <atomic>
#include <deque>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace mujoco::studio {
class SimControl;
} // namespace mujoco::studio

namespace mujoco_nexus::studio {

/**
 * IControlBackend for a Studio-owned simulation.
 *
 * Studio's physics lock is private, so off-thread Control API calls enqueue work that the Studio adapter drains
 * on the physics thread (ModelPlugin::do_update) into the sim control port. Pause and manual steps go through the
 * same StepControl the Studio GUI edits; GUI pause changes are mirrored back into the control snapshot.
 * Off-thread waits on the physics thread are bounded: ControlWithPhysicsLock throws std::runtime_error when Studio
 * runs no physics update in time (the abandoned work is never run later).
 *
 * A model load takes a file path or MJCF text (a path when it ends in .xml, .mjb or .mjz or names a regular file) and
 * returns once Studio has the request: the operational status is 1 until the new model is bound and 0 again after,
 * whatever the outcome, and ControlLoadResult then tells which. The calling thread first loads the model the way Studio
 * will, so one that does not load is refused with the running model untouched; only a load that fails after that
 * (the file changed in between) leaves Studio with its empty model, as Studio's own load does. One load is in flight at
 * a time, a second throws std::runtime_error. Reset and reload wait for Studio to run them on the physics thread (a
 * reload returns once the new model is bound); inside a physics callback they throw std::logic_error. Reload world
 * without a session is a stock reload plus a warning. Attach from an MJCF string is: the calling thread parses it and
 * queues a request, the physics thread stages it (a copy of the live spec with the child attached), Studio compiles the
 * copy and installs it with the running dynamics mapped by joint and actuator name (TakeAttachRequest / StageSpecChange
 * / FinishModelSwap, driven by the adapter), and the call returns only once Studio decided. A refusal throws
 * std::runtime_error with the prior model, spec and dynamics kept. Detach by body name takes the same path with the
 * body's subtree deleted from the staged copy; an unknown name is refused the same way. Reload world is: it composes
 * the session's cached robot into the re-parsed world on the calling thread (a failure throws there and nothing
 * changes), hands the compiled model to the physics thread, which installs it while keeping the running dynamics
 * (TakeWorldSwap / FinishWorldSwap, driven by the adapter), and returns only once Studio decided. A refusal throws
 * std::runtime_error with the prior model kept. It rebuilds exactly world + session robot: plugin attachments and
 * SpecEditor additions are not carried, nor mocap poses or userdata.
 */
class StudioControlBackend : public middleware::IControlBackend
{
public:
	/// `eval_mode` enables admin_hash checks for pause requests (see ControlSetAdminHash).
	/// `log_debug` is the optional verbose breadcrumb sink (empty: silent).
	explicit StudioControlBackend(bool eval_mode, std::function<void(const std::string &)> log_debug = {});

	// --- Studio adapter side ---
	/// Main thread, from LauncherConfig::on_app_ready while physics may already run: store only.
	void AttachSimControl(mujoco::studio::SimControl &port);
	/// Physics lock held: a new model replaced the previous one, whose pointers are now dangling.
	void OnModelLoaded();
	/// Physics lock held: Studio installed a model of its own load or reload. `path` is the file it came from, empty
	/// for MJCF text.
	void OnModelInstalled(const std::string &path);
	/// Physics lock held: plugins are bound to `model`; the model is operational. Every call starts a new Model
	/// Generation that ControlBorrowModel / ControlBorrowData / ControlModelGeneration report. `data` may be null.
	void OnModelBound(mjModel *model, mjData *data = nullptr);
	/// Physics lock held: applies queued requests through the port and mirrors GUI pause changes.
	void Drain();
	/// Physics lock held: one Studio step completed.
	void OnStepCompleted();
	/// Physics lock held: a model edit changed the live model, so the next recompile must carry it into the spec.
	void OnModelEdited();
	/// Physics lock held, around PrepareRecompile: the spec the SpecEditor is about to compile (nullptr clears it).
	void SetRecompileSpec(mjSpec *spec);
	/// After LaunchStudio returned: fails queued and future requests loudly.
	void Close();
	/// Before Studio starts: the world and robot Reload world rebuilds from.
	void SetWorldReloadSession(WorldReloadSession session);
	/// Any thread: whether Reload world has a session to rebuild from.
	bool HasWorldReloadSession() const;
	/// Physics lock held: composes the session's inputs into a spec the caller owns (mj_deleteSpec), provided their
	/// digest still equals the one of the live model. Returns nullptr with the reason in `error` when the inputs
	/// changed since the load or the compose fails, and nullptr with an empty `error` when there is no session.
	mjSpec *ComposeLiveSpec(std::string &error);
	/// Physics lock held: moves the compiled model a Reload world composed into `mjb`; false when none is waiting.
	/// The swap then counts as in flight until FinishModelSwap.
	bool TakeWorldSwap(std::vector<std::byte> &mjb);
	/// Physics lock held: moves the oldest waiting Attach request in flight; false when none waits. It stays in flight
	/// until FinishModelSwap.
	bool TakeAttachRequest();
	/// Physics lock held, for the request TakeAttachRequest took: a copy of `live_spec` with the requested child
	/// attached, the requested body's subtree deleted, or the requested spec edit applied, which the caller owns. A
	/// Detach adds the deleted body's name to `removed_bodies`. Throws std::runtime_error (`live_spec` untouched) when
	/// the parent or body is unknown, a name collides, or MuJoCo rejects the change.
	mjSpec *StageSpecChange(mjSpec *live_spec, std::vector<std::string> &removed_bodies);
	/// Physics lock held: Studio decided the swap taken last (world swap or Attach); `error` is nullptr when the model
	/// is installed, otherwise why the prior model was kept. Wakes the caller waiting for it. When an Attach/Detach
	/// swap installed but plugin rebind recorded failures via RecordInFlightAttachPluginFailures, the Attach outcome
	/// still fails (model stays installed; no rollback).
	void FinishModelSwap(const char *error);
	/// Physics lock held: true while TakeAttachRequest has claimed a request that FinishModelSwap has not finished.
	bool HasInFlightAttach();
	/// Physics lock held: stash plugin Load failures from post_editor_compile for the in-flight Attach/Detach.
	/// FinishModelSwap consumes them into the Attach outcome when Studio's swap error is null.
	void RecordInFlightAttachPluginFailures(std::string message);

	// --- Embedding process side (StudioServerHandle) ---
	/// Off-thread: Studio speed as a multiple of real time (above 1 runs faster than real time, 0 is unbound).
	/// Throws std::invalid_argument for a negative, non-finite or below-minimum factor, std::runtime_error when no
	/// physics update applies it in time (it is then never applied).
	void SetRealTimeFactor(double rt_factor);
	/// Effective factor (0 when unbound) as of the last physics update, including GUI changes.
	double RealTimeFactor() const;

	/// Marks the current thread as running inside a Studio ModelPlugin callback (physics lock held).
	class PhysicsScope
	{
	public:
		PhysicsScope();
		~PhysicsScope();
		PhysicsScope(const PhysicsScope &)            = delete;
		PhysicsScope &operator=(const PhysicsScope &) = delete;

	private:
		bool previous_;
	};

	// --- IControlBackend ---
	void ControlWithPhysicsLock(const std::function<void()> &func) override;
	std::uint64_t ControlAdmissionEpoch() const override;
	SimulationControlSnapshot ControlSnapshot() const override;
	mjOption *ControlModelOption() override;
	/// Live model of the current Model Generation, nullptr while none is bound. Only valid inside
	/// ControlWithPhysicsLock: a recompile or reload frees it on the physics thread.
	const mjModel *ControlBorrowModel() const;
	/// Live data matching ControlBorrowModel, same lifetime rule; nullptr while none is bound.
	mjData *ControlBorrowData() const;
	/// Off-thread: runs `body` on the physics thread and keeps it there until `body` returns, so nothing steps and no
	/// model is swapped meanwhile. Same bounded start as ControlWithPhysicsLock (throws std::runtime_error when the
	/// physics thread does not take `body` in time), but `body` is expected to run long. std::logic_error inside a
	/// physics callback, where it would park the thread it waits for.
	void ControlHoldPhysics(const std::function<void()> &body);
	/// Physics thread only: `body` may write the live model and data. `edits_model` marks the model edited, so the
	/// next recompile carries the values into the spec. std::logic_error elsewhere, std::runtime_error with no model.
	void ControlEditLive(const std::function<void(mjModel *, mjData *)> &body, bool edits_model);
	/// Off-thread: runs `apply` once on the physics thread with the live model and data, between steps. Same bounded
	/// start as ControlWithPhysicsLock (std::runtime_error when the physics thread does not take it in time, then
	/// `apply` never runs); what `apply` throws reaches the caller. It must check everything before it writes, since
	/// nothing undoes a partial write. Does not hold physics afterwards. std::logic_error inside a physics callback;
	/// while a ControlHoldPhysics body is parked it times out like any other physics wait.
	void ControlApplyDataEdits(std::function<void(mjModel *, mjData *)> apply) override;
	void ControlApplyModelEdits(std::function<void(mjModel *, mjData *)> apply) override;
	void ControlReadModel(const std::function<void(const mjModel &, const mjData &)> &read) override;
	/// The spec edit goes through the Attach/Detach swap (staged copy, compile, state mapped by name), so a refusal
	/// throws std::runtime_error with the prior model, spec and dynamics kept.
	void ControlEditSpec(const std::function<void(mjSpec &)> &edit) override;
	/// Counts model installs (load, reload, recompile, attach); a view cached against an older value is stale.
	std::uint64_t ControlModelGeneration() const;
	bool ControlHasModel() const override;
	void ControlNotifySettingsChanged() override;
	bool ControlVerifyAdminHash(const std::string &hash) override;
	void ControlSetPaused(bool paused, bool notify_settings_changed) override;
	void ControlSetAdminHash(const std::string &hash) override;
	std::string ControlAdminHash() const override;
	bool ControlEvalMode() const override;
	bool ControlOnPhysicsThread() const override;
	bool ControlWaitPhysicsQuiescent() override;

	bool ControlAdmitManualSteps(int num_steps, ManualStepToken *token) override;
	ManualStepSnapshot ControlManualStepSnapshot(ManualStepToken token) const override;
	ManualStepSnapshot ControlWaitManualStepUpdate(ManualStepToken token, int observed) const override;
	bool ControlCancelManualSteps(ManualStepToken token) override;
	void ControlAcknowledgeManualStep(ManualStepToken token) override;

	void ControlRequestReset() override;
	void ControlRequestReload() override;
	void ControlRequestReloadWorld() override;
	void ControlRequestReloadWorldFromPath(const std::string &world_path,
	                                       const std::optional<WorldPlacement> &placement) override;
	void ControlRequestShutdown() override;
	/// True once Core asked for shutdown; the Studio host polls it as a quit request.
	bool ShutdownRequested() const { return control_state_.IsShutdownRequested(); }
	/// 0 when idle, 1 while a model load is in flight.
	int ControlOperationalStatus() override;
	/// Path and count of the models Studio installed, and the speed it measured as of the last physics update.
	HostLoadInfo ControlHostLoadInfo() const override;
	std::size_t ControlMaxModelStringLength() const override;
	void ControlQueueModelStringLoad(const std::string &model) override;
	bool ControlLoadResult(char *load_error, int error_sz) override;

	/// Copies model values into the spec only when a live model edit happened since the last recompile. A
	/// SpecEditor edit lives in the spec only, and mj_copyBack would overwrite it with the stale model value, so an
	/// unedited model is never copied back. Throws std::runtime_error when an edit is pending but cannot be copied.
	void ControlCopyBackToSpec() override;
	std::string ControlAttachFromString(const std::string &mjcf, const std::string &parent_name) override;
	std::string ControlAttachFromPath(const std::string &path, const std::string &parent_name) override;
	std::string ControlAttachFromSpec(mjSpec *child, const std::string &parent_name) override;
	void ControlDetachBody(const std::string &body_name) override;
	/// SetRealTimeFactor, refused (std::logic_error) on the physics thread, which would wait on itself.
	void ControlSetRealTimeFactor(double factor) override;
	double ControlRealTimeFactor() const override;
	void ControlLogDebug(const std::string &message) override;
	void ControlLogWarn(const std::string &message) override;
	void ControlLogError(const std::string &message) override;

private:
	using Request = std::packaged_task<void(mujoco::studio::SimControl &)>;

	std::future<void> Submit(std::function<void(mujoco::studio::SimControl &)> apply);

	const bool eval_mode_;
	std::function<void(const std::string &)> log_debug_;
	mutable std::mutex admin_hash_mutex_;
	std::string admin_hash_;

	std::atomic<mujoco::studio::SimControl *> port_{ nullptr };
	std::atomic<mjModel *> model_{ nullptr };
	std::atomic<mjData *> data_{ nullptr };
	std::atomic<std::uint64_t> model_generation_{ 0 };
	// Physics lock held.
	mjSpec *recompile_spec_ = nullptr;
	bool model_edited_      = false;
	std::atomic<std::uint64_t> admission_epoch_{ 0 };
	std::atomic<double> real_time_factor_{ 1.0 };
	std::atomic<double> measured_real_time_factor_{ 0.0 };
	std::atomic<int> load_count_{ 0 };
	mutable std::mutex model_path_mutex_;
	std::string model_path_;
	SimulationControlState control_state_;

	std::mutex queue_mutex_;
	std::deque<Request> queue_;
	bool closed_ = false;

	mutable std::mutex world_reload_mutex_;
	std::optional<WorldReloadSession> world_reload_session_;
	struct WorldSwap;
	struct AttachRequest;
	// Staged by the caller, taken by the physics thread; both guarded by world_reload_mutex_.
	std::shared_ptr<WorldSwap> pending_world_swap_;
	std::shared_ptr<WorldSwap> in_flight_world_swap_;

	/// Composes, queues the result for Studio and waits for its decision. `replacement`, when set, replaces the whole
	/// stored session once Studio installed the model; otherwise the stored session only takes the new digest.
	void RunWorldReload(const std::function<std::string()> &compose_world,
	                    const std::function<std::string()> &hash_inputs, std::optional<WorldReloadSession> replacement);

	/// Queues an attach of `child` (owned from here on) under `parent_name` and waits for Studio's decision. Shared by
	/// the string, path and spec variants.
	std::string AttachChild(std::unique_ptr<mjSpec, void (*)(mjSpec *)> child, const std::string &parent_name);
	/// Queues `request` and waits for Studio's decision; throws std::runtime_error when it was refused.
	void RunAttach(const std::shared_ptr<AttachRequest> &request);
	std::mutex attach_mutex_;
	std::deque<std::shared_ptr<AttachRequest>> pending_attaches_;
	std::shared_ptr<AttachRequest> in_flight_attach_;
	// Physics-thread only between PostCompile and FinishModelSwap for an in-flight Attach/Detach.
	std::string in_flight_attach_plugin_failures_;

	/// Studio finished the load Core queued (physics lock held, called from Studio's load request); `error` is empty
	/// when the model is installed. Studio installs a model either way, which still has to be bound before the load
	/// counts as done.
	void OnLoadDone(std::string error);
	/// Ends the load in flight with its outcome; a no-op when none is.
	void FinishLoad(bool ok, std::string error);

	std::atomic<bool> load_in_flight_{ false };
	// Studio installed a model for the load; the next OnModelBound ends it.
	std::atomic<bool> load_awaiting_bind_{ false };
	mutable std::mutex load_result_mutex_;
	bool load_ok_ = false;
	std::string load_error_;

	// Physics lock held.
	std::optional<bool> port_paused_;
	bool single_step_outstanding_ = false;
};

} // namespace mujoco_nexus::studio
