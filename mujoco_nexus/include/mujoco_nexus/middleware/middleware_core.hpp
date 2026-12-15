#pragma once

#include <mujoco_nexus/description_snapshot.hpp>
#include <mujoco_nexus/dof_param.hpp>
#include <mujoco_nexus/generation.hpp>
#include <mujoco_nexus/middleware/i_config_source.hpp>
#include <mujoco_nexus/middleware/detail/i_control_backend.hpp>
#include <mujoco_nexus/middleware/i_time_publisher.hpp>
#include <mujoco_nexus/model_edit_batch.hpp>
#include <mujoco_nexus/plugin_adapter.hpp>
#include <mujoco_nexus/plugin_host.hpp>
#include <mujoco_nexus/runtime_options.hpp>
#include <mujoco_nexus/simulation_control_state.hpp>
#include <mujoco_nexus/simulation_info.hpp>

#include <atomic>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <thread>
#include <optional>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

namespace mujoco_nexus::middleware {

struct ManualStepRequest
{
	bool accepted         = false;
	ManualStepToken token = 0;
};

/// Which part of the step loop may write claimed DOF params. Plugin Control/Passive never see anything but kClosed.
enum class DofWriteWindowKind
{
	kClosed,
	kLoad,
	kLastStage,
};

/**
 * Simulation Middleware Core.
 *
 * Flavor-agnostic; talks to the outside only through IConfigSource, ITimePublisher and (for the
 * Simulation Control API) IControlBackend. Does not own the ports. Hosts the Simulation Control API and
 * Runtime Options apply/get (Loading Window, admin_hash), the Plugin Host (explore/load/
 * execute/dispatch via an injected IPluginAdapterFactory) and the state-preserving rebind hooks that run on a
 * model generation change:
 *   1. RebindPlugins(): quiesce the old Plugin Generation, bump the Plugin Generation, rebuild every plugin by
 *      name through the factory (name-keyed rebind: no plugin instance or state survives a generation).
 *   2. ApplyPendingRuntimeOptions(): re-apply the pending Runtime Options patch to the new model's options.
 * The Core never holds a MujocoEnv: physics-lock exclusion goes through IControlBackend::ControlWithPhysicsLock
 * and the plugin factory is injected, so a Studio host can rehost the Core with its own backend.
 *
 * Residual: `mj_copyBack` of a live mjSpec is not performed; reload recompiles from source and the spec is
 * owned by the host.
 * Plugins reach the server through a ServerContext the flavor's factory hands them, never through the host.
 */
class MiddlewareCore
{
public:
	MiddlewareCore(IConfigSource &config_source, ITimePublisher &time_publisher);
	MiddlewareCore(IConfigSource &config_source, ITimePublisher &time_publisher, IControlBackend &control_backend);
	/// Control-only construction; config/time ports MUST be attached via AttachPorts() before use,
	/// otherwise config_source()/time_publisher() throw std::logic_error.
	explicit MiddlewareCore(IControlBackend &control_backend);
	~MiddlewareCore();

	MiddlewareCore(const MiddlewareCore &)            = delete;
	MiddlewareCore &operator=(const MiddlewareCore &) = delete;

	IConfigSource &config_source() const;
	ITimePublisher &time_publisher() const;
	/// Replaces the (inert) default ports with the flavor adapters. Ports must outlive the Core.
	void AttachPorts(IConfigSource &config_source, ITimePublisher &time_publisher);

	// --- Simulation Control API (throws std::logic_error when no control backend is attached) ---
	SimulationControlSnapshot GetControlSnapshot() const;
	/// The control snapshot joined with what the host knows of its model (path, load count, measured speed) and the
	/// real-time factor last applied, so remote clients get one consistent view. Throws what
	/// IControlBackend::ControlHostLoadInfo and ControlRealTimeFactor throw.
	SimulationInfo GetSimulationInfo() const;
	/// 0 ready, 1 loading, >= 2 issued; see OperationalStatusDescription.
	int OperationalStatus() const;
	/// The host's own admin hash check: any hash passes outside eval mode. For callers that expose a request to
	/// remote clients and have no Core setter to do the check.
	bool VerifyAdminHash(const std::string &admin_hash) const;
	bool TogglePaused(bool paused, const std::string &admin_hash = std::string(), bool blocking = false);
	/// Parameter-driven pause (no unauthorized-pause check; callers are the parameter/reconfigure surfaces).
	void SetPaused(bool paused, bool notify_settings_changed = true);
	void SetAdminHash(const std::string &admin_hash);
	std::string admin_hash() const;
	bool eval_mode() const;
	bool Step(int num_steps = 1, bool blocking = true);
	bool RequestManualSteps(int num_steps);
	ManualStepRequest RequestManualStepsWithToken(int num_steps);
	ManualStepSnapshot GetManualStepSnapshot(ManualStepToken token) const;
	ManualStepSnapshot WaitForManualStepUpdate(ManualStepToken token, int observed_pending_steps) const;
	bool CancelManualSteps(ManualStepToken token = 0);
	void AcknowledgeManualStep(ManualStepToken token);
	void Reset();
	/// False, with an error log, when the host does not support or fails the request (its backend throws). Never throws.
	bool RequestReset();
	bool RequestReload();
	/// Reloads only the world of a description-bundle session, keeping the robot and the running dynamics. Returns
	/// once the new model is installed. False, with an error log, when the host has no such session, the world cannot
	/// be composed, or the host refuses the install; the prior model stays.
	bool RequestReloadWorld();
	/// Reload world for another world: `world_path` is a world file the session's cached robot is composed into, at
	/// `placement` or, unset, at the world's spawn_frame. Same waiting and failure contract as RequestReloadWorld; on
	/// success the session switches to this world and placement, so later empty Reload world requests rebuild it. An
	/// empty `world_path` is RequestReloadWorld, which has no placement to apply: with one it is refused rather than
	/// ignored.
	bool RequestReloadWorldFromPath(const std::string &world_path,
	                                const std::optional<WorldPlacement> &placement = std::nullopt);
	/// Ends the host; the admin hash gate is the same as for pausing. False when rejected.
	bool RequestShutdown(const std::string &admin_hash = {});
	bool LoadModelFromString(const std::string &model, char *load_error = nullptr, int error_sz = 0);

	// --- Attach / Detach ---
	// Each verifies the admin hash first (same gate as pausing). A bad hash throws std::runtime_error before the
	// host is touched; host failures propagate unchanged and leave the prior model in place.
	/// Attaches an MJCF string under `parent_name` (body, else frame; "world" for the worldbody). Returns the
	/// attached root body name.
	std::string AttachFromString(const std::string &mjcf, const std::string &parent_name, const std::string &admin_hash);
	std::string AttachFromPath(const std::string &path, const std::string &parent_name, const std::string &admin_hash);
	/// Does not take ownership of `child`.
	std::string AttachFromSpec(mjSpec *child, const std::string &parent_name, const std::string &admin_hash);
	/// Removes the body named `body_name` and its subtree; any body name is accepted, including robot bodies.
	void DetachBody(const std::string &body_name, const std::string &admin_hash);

	// --- Body / geom state (Studio RosAPI semantics) ---
	// Setters verify the admin hash first (a bad one throws std::runtime_error before the host is touched), then
	// check every requested change against the live model and throw std::invalid_argument, naming the offender,
	// before anything is applied. A request that passes is applied in a fixed order: spec edits (geom type and size,
	// which recompile the model and carry the running state over by name), then one model edit batch (body mass,
	// geom friction) on the model that follows, then data writes (free-joint pose, twist, reset). A host failure in
	// one stage (std::runtime_error) leaves the later stages unapplied but does not undo an earlier one.
	// None of them may run inside a physics callback (std::logic_error: they wait for the physics thread) and all
	// throw std::runtime_error when no model is bound.
	void SetBodyState(const BodyStateEdit &edit, const std::string &admin_hash);
	/// `name` is a body, else a geom whose parent body is meant.
	BodyState GetBodyState(const std::string &name, const std::string &admin_hash);
	void SetGeomProperties(const GeomPropertiesEdit &edit, const std::string &admin_hash);
	GeomProperties GetGeomProperties(const std::string &geom, const std::string &admin_hash);

	// --- Equality constraints ---
	// Same staging as the body and geom setters: the admin hash first, then the whole request is checked against the
	// live model and refused with std::invalid_argument naming the offender (unknown constraint, type mismatch, a
	// field the type has no use for, an unknown element) before anything is applied. Element changes go through the
	// spec (the compiler owns the object ids); values, solver parameters and the active flag are written live and
	// survive a later recompile. Not from a physics callback (std::logic_error); std::runtime_error when no model.
	void SetEqConstraint(const EqConstraintEdit &edit, const std::string &admin_hash);
	EqConstraint GetEqConstraint(const std::string &name, const std::string &admin_hash);

	// --- Initial joint states ---
	/// Writes the given joint positions and velocities into the live data (a position write zeroes that DOF's
	/// velocity and applied force first, then velocities land) and runs mj_forward. The whole request is checked
	/// against the live model first: an unknown joint, a wrong value count or a non-finite value throws
	/// std::invalid_argument naming it and nothing is written. Not from a physics callback (std::logic_error);
	/// std::runtime_error when no model is bound. No admin_hash gate: the caller that exposes it remotely gates it.
	void LoadInitialJointStates(const InitialJointStates &states);

	// --- Real-time factor ---
	/// 0 = unbound, otherwise an exact multiple of real time (above 1 allowed). Waits for the host to apply it, so
	/// not from a physics callback. Throws what IControlBackend::ControlSetRealTimeFactor throws; the prior factor
	/// stays on a throw. No admin_hash gate here: the caller that exposes it to a remote client gates it.
	void SetRealTimeFactor(double factor);
	/// The factor last applied (0 = unbound).
	double RealTimeFactor() const;

	// --- Runtime Options ---
	RuntimeOptionsTransactionResult GetRuntimeOptions();
	RuntimeOptionsTransactionResult ApplyRuntimeOptions(const std::vector<RuntimeOptionInput> &input);
	OptionsEpoch options_epoch() const { return options_epoch_; }
	/// Bumps the epoch for a Runtime Options write performed outside ApplyRuntimeOptions (startup patch).
	OptionsEpoch AdvanceOptionsEpoch();
	/// Startup Runtime Options patch, applied once to the next model generation (rebind hook).
	void SetPendingRuntimeOptionsPatch(const RuntimeOptionsPatch &patch);
	void ClearPendingRuntimeOptions();
	bool HasPendingRuntimeOptions() const { return has_pending_runtime_options_; }
	/// Applies and consumes the pending patch on `option` (bumps the epoch). Returns the validation error when
	/// the patch is rejected (patch is dropped either way). No-op without a pending patch.
	std::optional<RuntimeOptionsError> ApplyPendingRuntimeOptions(mjOption &option);
	/// Re-applies the last successfully applied Runtime Options to `option` (bumps the epoch). Not consumed:
	/// repeats on every call. No-op when nothing was applied yet.
	std::optional<RuntimeOptionsError> ReapplyLastRuntimeOptions(mjOption &option);

	// --- Model edits (name-keyed edits of the compiled mjModel) ---
	/// Never blocks on physics. A batch overlapping a still-pending (entity kind, name, field) is rejected whole:
	/// the returned id is already completed with the reason. Any thread.
	ModelEditBatchId SubmitModelEditBatch(const ModelEditBatch &batch);
	/// nullopt while the batch is pending; a completed result is returned once and then forgotten.
	/// Throws std::invalid_argument for an id that is unknown or was already collected.
	std::optional<ModelEditBatchResult> PollModelEditBatch(ModelEditBatchId id);
	/// Validates and applies every pending batch, one atomic batch at a time, and returns the batches it completed.
	/// PHYSICS THREAD ONLY (it writes the live model), never inside mj_step. A valid batch ends with mj_setConst on
	/// the live data so derived constants follow the edited fields; kinematics/mass matrix stay stale until the
	/// caller runs mj_forward. Ordering vs pause: the host calls this every update while a model is bound, paused or
	/// not, so a batch is applied before the first step that follows an unpause (RequestPause(false)).
	std::vector<CompletedModelEditBatch> ApplyPendingModelEdits(mjModel &model, mjData &data);
	/// Fails every pending batch with `reason` (model generation change). Applied edits die with the old model.
	/// PHYSICS THREAD ONLY, serialized with ApplyPendingModelEdits.
	void ClearPendingModelEdits(const std::string &reason);

	// --- Claimed DOF params (hot-path damping/frictionloss writers) ---
	// Claims are exclusive with the batch path: a claimed (joint, field) rejects batches, and a pending batch blocks
	// the claim. The write window is the only time Core holds a mutable model; plugins still see a const one.
	/// PHYSICS THREAD ONLY. Publishes `model` as writable for `kind` until CloseDofWriteWindow. Throws
	/// std::logic_error when a window is already open. Prefer ScopedDofWriteWindow.
	void OpenDofWriteWindow(mjModel &model, ModelGeneration generation, DofWriteWindowKind kind);
	/// PHYSICS THREAD ONLY. Drops the mutable model; idempotent.
	void CloseDofWriteWindow();
	DofWriteWindowKind dof_write_window() const { return write_window_kind_; }
	/// PHYSICS THREAD ONLY, inside the Load window. Resolves `joint` once. Only kDofDamping and kDofFrictionloss may be
	/// claimed. Throws std::logic_error outside the Load window or when the key is already claimed or has a pending
	/// batch, std::invalid_argument for an unknown joint or a field that is not claimable.
	DofParamHandle ClaimDofParam(const std::string &joint, ModelEditField field);
	/// PHYSICS THREAD ONLY. See DofParamWriter::set. No allocation and no lock unless it throws.
	void SetDofParam(DofParamHandle handle, double value);

	// --- Resolved description ---
	/// Records the description the live model was converted from (null: not from a description bundle). The host
	/// calls it before the plugins of that model bind; it is not synchronized, so never while plugins can read it.
	void SetDescriptionSnapshot(std::shared_ptr<const DescriptionSnapshot> snapshot);
	/// Null when the live model is not from a description bundle. Plugins read it from `Load` on.
	std::shared_ptr<const DescriptionSnapshot> description() const;

	// --- Plugin Host (explore/load/execute/dispatch) ---
	/// Creates the Plugin Host over the flavor-private factory. The factory must outlive the Core.
	void AttachPluginFactory(IPluginAdapterFactory &factory);
	bool HasPluginHost() const { return plugin_host_ != nullptr; }
	/// Rebind hook for a model generation change: new Plugin Generation, fresh plugins by name.
	/// Throws std::logic_error when no factory is attached.
	PluginLoadReport RebindPlugins(const mjModel *model, mjData *data, ModelGeneration model_generation);
	/// Result of AfterRecompile: plugin load outcome and the Runtime Options re-apply outcome.
	struct AfterRecompileResult
	{
		PluginLoadReport plugins;
		std::optional<RuntimeOptionsError> options_error;
	};
	/// Called before a spec recompile. Nothing to persist yet: model-side runtime edits are not copied back into the
	/// spec until a spec editing product needs them.
	void PrepareRecompile();
	/// Called with the recompiled model: new Plugin Generation (RebindPlugins) and Runtime Options re-apply.
	/// `model_generation` must be newer than the one the plugins are bound to.
	/// Throws std::logic_error without a Plugin Host or `model`.
	AfterRecompileResult AfterRecompile(mjModel *model, mjData *data, ModelGeneration model_generation);
	/// Destroys the active Plugin Generation. No-op without a Plugin Host.
	void QuiescePlugins();
	/// Closes handle admission and drains admitted calls; call outside a handle callback.
	void InvalidatePluginHandles();
	/// Active geom-pair binding from the last RebindPlugins; empty when no consumer owns pairs.
	const GeomPairBinding &GeomPairs() const { return geom_pairs_; }
	/// Both are published before the plugins of a rebind load, so a plugin's Load already sees its own generations.
	PluginGeneration plugin_generation() const { return PluginGeneration(plugin_generation_.load()); }
	ModelGeneration plugin_model_generation() const { return ModelGeneration(plugin_model_generation_.load()); }

	void DispatchControl(ModelGeneration, const mjModel *, mjData *);
	void DispatchPassive(ModelGeneration, const mjModel *, mjData *);
	void DispatchRender(ModelGeneration, const mjModel *, mjData *, mjvScene *);
	void DispatchLastStage(ModelGeneration, const mjModel *, mjData *);
	void ResetPlugins(ModelGeneration);
	void NotifyPluginGeometryChanged(ModelGeneration, const mjModel *, mjData *, int geom_id);

	std::vector<PluginStat> PluginStatistics() const;
	std::size_t ReadyPluginCount() const;
	/// Throws std::runtime_error when no Plugin Generation is active.
	ModelGeneration ActivePluginModelGeneration() const;
	std::vector<PluginLoadFailure> PluginDiagnostics() const;
	std::vector<PluginHandle> GetPluginHandles() const;

	/// Runs `func(const ScopedPluginAccess&)` under the physics lock; the access is generation checked.
	template <typename Func>
	decltype(auto) WithPluginAccess(Func &&func) const
	{
		return RunWithPluginHost([&](PluginHost &host) { return host.AcquireScopedAccess(); }, std::forward<Func>(func));
	}
	template <typename Func>
	decltype(auto) WithPluginAccess(PluginGeneration expected_generation, Func &&func) const
	{
		return RunWithPluginHost([&](PluginHost &host) { return host.AcquireScopedAccess(expected_generation); },
		                         std::forward<Func>(func));
	}
	template <typename Func>
	decltype(auto) WithPluginAccess(ModelGeneration expected_model_generation, PluginGeneration expected_generation,
	                                Func &&func) const
	{
		return RunWithPluginHost(
		    [&](PluginHost &host) { return host.AcquireScopedAccess(expected_model_generation, expected_generation); },
		    std::forward<Func>(func));
	}

private:
	PluginHost &RequirePluginHost() const;

	template <typename Acquire, typename Func>
	auto RunWithPluginHost(Acquire &&acquire, Func &&func) const
	{
		using Result  = std::decay_t<std::invoke_result_t<Func, const ScopedPluginAccess &>>;
		auto &backend = Backend();
		if constexpr (std::is_void_v<Result>) {
			backend.ControlWithPhysicsLock([&]() {
				auto access = acquire(RequirePluginHost());
				std::invoke(func, access);
			});
		} else {
			std::optional<Result> result;
			backend.ControlWithPhysicsLock([&]() {
				auto access = acquire(RequirePluginHost());
				result.emplace(std::invoke(func, access));
			});
			return std::move(*result);
		}
	}

	IControlBackend &Backend() const;

	IConfigSource *config_source_     = nullptr;
	ITimePublisher *time_publisher_   = nullptr;
	IControlBackend *control_backend_ = nullptr;
	OptionsEpoch options_epoch_;
	RuntimeOptionsPatch pending_runtime_options_;
	bool has_pending_runtime_options_ = false;
	std::optional<RuntimeOptionsSnapshot> last_applied_runtime_options_;
	std::shared_ptr<const DescriptionSnapshot> description_;

	// Plugin Host. Declared last so plugins are destroyed first.
	IPluginAdapterFactory *plugin_factory_                         = nullptr;
	std::shared_ptr<PluginHandleAccessState> plugin_handle_access_ = PluginHandleAccessState::Create();
	GeomPairBinding geom_pairs_;
	/// Keeps geom-pair breadcrumb lambdas safe if a binding outlives this Core.
	std::shared_ptr<int> log_lifetime_ = std::make_shared<int>(0);
	std::atomic<std::uint64_t> plugin_generation_{ 0 };
	std::atomic<std::uint64_t> plugin_model_generation_{ 0 };
	std::unique_ptr<PluginHost> plugin_host_;

	struct DofClaim
	{
		std::string joint;
		ModelEditField field;
		ModelGeneration generation;
		std::uint64_t claim_id;
		/// The model the claim was made on and the span values at claim time. Restored only while the write window
		/// still holds that same model (and generation); otherwise the model was replaced and is never touched.
		mjModel *model;
		DofSpan span;
		std::vector<double> restore;
	};
	/// Never reset, so claim ids stay unique across teardowns. Guarded like dof_claims_.
	std::uint64_t next_claim_id_ = 1;
	/// Slot index is the handle's slot; entries are only added by the physics thread and cleared at teardown.
	/// Mutated under model_edit_mutex_ so SubmitModelEditBatch can read it from any thread.
	std::vector<DofClaim> dof_claims_;
	void ClearDofClaims();
	// Physics thread only.
	mjModel *write_model_ = nullptr;
	ModelGeneration write_generation_;
	DofWriteWindowKind write_window_kind_ = DofWriteWindowKind::kClosed;
	/// Thread that opened the window; claim and set from any other thread throw instead of racing the model.
	std::thread::id write_thread_;

	struct PendingModelEdit
	{
		ModelEditBatchId id;
		ModelEditBatch batch;
	};
	/// Guards only the queue bookkeeping; never held while writing the model.
	std::mutex model_edit_mutex_;
	ModelEditBatchId next_model_edit_id_ = 1;
	std::vector<PendingModelEdit> pending_model_edits_;
	std::map<ModelEditBatchId, std::optional<ModelEditBatchResult>> model_edit_status_;
};

/// Opens the write window for its scope; closes it on exit, also when the dispatch throws.
class ScopedDofWriteWindow
{
public:
	ScopedDofWriteWindow(MiddlewareCore &core, mjModel &model, ModelGeneration generation, DofWriteWindowKind kind)
	    : core_(core)
	{
		core_.OpenDofWriteWindow(model, generation, kind);
	}
	~ScopedDofWriteWindow() { core_.CloseDofWriteWindow(); }

	ScopedDofWriteWindow(const ScopedDofWriteWindow &)            = delete;
	ScopedDofWriteWindow &operator=(const ScopedDofWriteWindow &) = delete;

private:
	MiddlewareCore &core_;
};

} // namespace mujoco_nexus::middleware

namespace mujoco_nexus {

template <typename Func>
decltype(auto) PluginHandle::WithAccess(Func &&func) const
{
	const auto access_state = access_state_;
	if (core_ == nullptr || !access_state) {
		throw std::runtime_error("plugin handle belongs to a destroyed Middleware Core");
	}
	auto lease = access_state->Acquire();
	return core_->WithPluginAccess(model_generation_, generation_, std::forward<Func>(func));
}

template <typename Backend, typename Func>
decltype(auto) PluginHandle::WithBackend(Func &&func) const
{
	return WithAccess([this, &func](const ScopedPluginAccess &access) -> decltype(auto) {
		auto *backend = access.BackendObject<Backend>(name_, type_);
		return std::invoke(std::forward<Func>(func), *backend);
	});
}

} // namespace mujoco_nexus
