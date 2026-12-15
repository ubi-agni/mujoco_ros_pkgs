#include <mujoco_nexus/studio/studio_adapter.hpp>

#include <mujoco_nexus/collision_override.hpp>
#include <mujoco_nexus/studio/web/web_frame.hpp>
#include <studio/ux/plugin.h>

#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>

namespace mujoco_nexus::studio {

namespace {

using mujoco::studio::ModelPlugin;
using mujoco::studio::SpecEditorPlugin;

// Studio cannot unregister plugins, so they are registered once per process and dispatch to the adapter of the
// server that is running.
std::once_flag registered;
std::atomic<StudioAdapter *> active{ nullptr };

// Studio runs plugins only inside RunStudioServer, while its adapter exists.
StudioAdapter &Self()
{
	StudioAdapter *adapter = active.load();
	if (adapter == nullptr) {
		std::fprintf(stderr, "[mujoco_ros studio] Studio ran a mujoco_ros plugin without an attached adapter\n");
		std::abort();
	}
	return *adapter;
}

// Set between pre_step and post_step on the stepping thread only, so the global MuJoCo callbacks dispatch for
// Studio's mj_step but not for paused mj_forward calls or any other thread's MuJoCo work.
thread_local StudioAdapter *stepping_adapter = nullptr;

} // namespace

StudioAdapter::StudioAdapter(middleware::MiddlewareCore &core, StudioControlBackend &backend,
                             rendering::OffscreenHost &offscreen, bool sim_time_rewind, bool allow_web_active)
    : viewers_(allow_web_active)
    , core_(core)
    , backend_(backend)
    , offscreen_(offscreen)
    , time_policy_(sim_time_rewind, core.time_publisher())
{
	if (!core_.HasPluginHost()) {
		throw std::logic_error("StudioAdapter: attach a plugin factory to the Middleware Core first");
	}
	if (mjcb_passive != nullptr || mjcb_control != nullptr) {
		throw std::logic_error("StudioAdapter: mjcb_passive/mjcb_control are already installed by someone else");
	}
	StudioAdapter *expected = nullptr;
	if (!active.compare_exchange_strong(expected, this)) {
		throw std::logic_error("StudioAdapter: only one adapter may be attached to Studio at a time");
	}
	std::call_once(registered, &StudioAdapter::RegisterWithStudio);
	viewers_.Register(native_viewer_, ViewerKind::Native);
}

void StudioAdapter::RegisterWithStudio()
{
	ModelPlugin model_plugin;
	model_plugin.name              = "mujoco_ros.middleware";
	model_plugin.post_model_loaded = &StudioAdapter::PostModelLoaded;
	model_plugin.do_update         = &StudioAdapter::DoUpdate;
	model_plugin.pre_step          = &StudioAdapter::PreStep;
	model_plugin.post_step         = &StudioAdapter::PostStep;
	model_plugin.post_reset        = &StudioAdapter::PostReset;
	mujoco::studio::RegisterPlugin(model_plugin);

	SpecEditorPlugin spec_editor;
	spec_editor.name        = "mujoco_ros.spec_editor";
	spec_editor.pre_compile = &StudioAdapter::PreCompile;
	// RecompileModel (RequestRecompile / ObjectLauncher) already runs post_editor_compile inside BuildModel.
	// Do not also set post_compile to PostCompile — that would AfterRecompile twice and bump generation by 2.
	spec_editor.post_compile = nullptr;
	// SpecEditor Compile and Attach/Detach swaps notify only through post_editor_compile.
	spec_editor.pre_editor_compile  = &StudioAdapter::PreEditorCompile;
	spec_editor.post_editor_compile = &StudioAdapter::PostCompile;
	spec_editor.take_model_swap     = &StudioAdapter::TakeModelSwap;
	spec_editor.take_spec_swap      = &StudioAdapter::TakeSpecSwap;
	spec_editor.model_swap_done     = &StudioAdapter::ModelSwapDone;
	mujoco::studio::RegisterPlugin(spec_editor);
}

StudioAdapter::~StudioAdapter()
{
	Shutdown();
	active.store(nullptr);
}

std::function<bool()> StudioAdapter::ViewerMutationGuard(ViewerConnectionId id)
{
	if (id != native_viewer_) {
		return [this, id] { return static_cast<bool>(viewers_.TryAcquireActiveOperation(id)); };
	}
	return [this] {
		const bool allowed = static_cast<bool>(viewers_.TryAcquireActiveOperation(native_viewer_));
		const int state    = allowed ? 1 : 0;
		if (last_mutation_guard_state_.exchange(state) != state && !allowed) {
			backend_.ControlLogDebug("Active lease denied for native viewer");
		}
		return allowed;
	};
}

void StudioAdapter::NativeUiSettled(bool visible)
{
	if (visible) {
		return;
	}
	if (viewers_.Unregister(native_viewer_)) {
		backend_.ControlLogDebug(
		    "Headless host: native viewer left the registry; the Active slot is open to a Web viewer");
	}
}

bool StudioAdapter::NativeViewerTakeControl()
{
	const bool granted = viewers_.TryTakeControl(native_viewer_) || viewers_.TryStealControl(native_viewer_);
	if (granted) {
		backend_.ControlLogDebug("Active lease granted to native viewer");
	} else {
		backend_.ControlLogDebug("Active lease take-control denied for native viewer");
	}
	return granted;
}

mujoco::studio::ViewerRoleStatus StudioAdapter::ViewerRoleStatus(ViewerConnectionId id) const
{
	const auto role = viewers_.Role(id);
	mujoco::studio::ViewerRoleStatus status;
	status.active      = role && *role == ViewerRole::Active;
	status.slot_vacant = viewers_.ActiveSlot() == ActiveSlotState::Vacant;
	// Native may displace an Active Web viewer; nothing else is stealable from the UI.
	status.slot_stealable = id == native_viewer_ && role && *role == ViewerRole::Passive &&
	                        viewers_.ActiveKind() == std::optional<ViewerKind>(ViewerKind::Web);
	return status;
}

void StudioAdapter::AttachSimControl(mujoco::studio::SimControl &port)
{
	backend_.AttachSimControl(port);
}

void StudioAdapter::CloseHandleAdmission()
{
	core_.InvalidatePluginHandles();
}

void StudioAdapter::Shutdown()
{
	CollisionOverride::Disarm();
	step_geom_pair_lease_.reset();
	step_collision_arm_ = {};
	CloseHandleAdmission();
	if (mjcb_passive == &StudioAdapter::PassiveInStep) {
		mjcb_passive = nullptr;
	}
	if (mjcb_control == &StudioAdapter::ControlInStep) {
		mjcb_control = nullptr;
	}
	backend_.Close();
	core_.QuiescePlugins();
}

void StudioAdapter::PostModelLoaded(ModelPlugin * /*self*/, const mjModel *model, const char *model_path)
{
	StudioControlBackend::PhysicsScope scope;
	auto &adapter = Self();
	// Studio has already freed the previous model; its plugins must not run again.
	adapter.core_.QuiescePlugins();
	adapter.core_.ClearPendingModelEdits("model generation changed (model reloaded)");
	adapter.backend_.OnModelLoaded();
	// A failed load leaves Studio's empty model, which is no model to count or name.
	if (model != nullptr) {
		adapter.backend_.OnModelInstalled(model_path != nullptr ? model_path : "");
	}
	adapter.model_generation_ = ModelGeneration(adapter.model_generation_.value() + 1);
	adapter.rebind_pending_   = true;
	adapter.backend_.ControlLogDebug("Model loaded: generation=" + std::to_string(adapter.model_generation_.value()) +
	                                 (model ? "" : " (empty)"));
	if (adapter.web_publisher_ != nullptr) {
		adapter.web_publisher_->OnModelLoaded(model);
	}
	// The host renders from its own model and data copies, so the freed model is never read.
	if (model == nullptr) {
		adapter.offscreen_.Quiesce();
		return;
	}
	adapter.BindOffscreen(*model);
}

void StudioAdapter::BindOffscreen(const mjModel &model)
{
	try {
		const auto status = offscreen_.BindModel(model, model_generation_);
		if (!status.ok()) {
			backend_.ControlLogError("Offscreen cameras unavailable for this model: " + status.message);
		}
	} catch (const std::exception &e) {
		backend_.ControlLogError(std::string("Offscreen cameras unavailable for this model: ") + e.what());
	}
}

bool StudioAdapter::DoUpdate(ModelPlugin * /*self*/, mjModel *model, mjData *data)
{
	StudioControlBackend::PhysicsScope scope;
	auto &adapter = Self();
	// post_model_loaded has no mjData, so plugins bind on the first update of a Model Generation, before its first
	// step.
	if (adapter.rebind_pending_) {
		adapter.rebind_pending_ = false;
		adapter.time_policy_.OnModelBound(*data);
		// Plugin Load may claim and seed DOF params; the window closes before anything else can write the model.
		const auto report = [&] {
			middleware::ScopedDofWriteWindow window(adapter.core_, *model, adapter.model_generation_,
			                                        middleware::DofWriteWindowKind::kLoad);
			return adapter.core_.RebindPlugins(model, data, adapter.model_generation_);
		}();
		adapter.backend_.ControlLogDebug(
		    "Plugins rebound: generation=" + std::to_string(adapter.model_generation_.value()) + ", adapters=" +
		    std::to_string(report.statistics.size()) + ", failures=" + std::to_string(report.failures.size()));
		for (const auto &failure : report.failures) {
			adapter.backend_.ControlLogError("Plugin '" + failure.name + "' of type '" + failure.type +
			                                 "' failed: " + failure.error);
		}
		if (const auto error = adapter.core_.ApplyPendingRuntimeOptions(model->opt)) {
			adapter.backend_.ControlLogError("Startup Runtime Options rejected: " + error->message);
		}
		adapter.backend_.OnModelBound(model, data);
	}
	adapter.time_policy_.OnUpdate(*model, *data);
	adapter.backend_.Drain();
	adapter.ApplyModelEdits(*model, *data);
	// Every update, paused or not, so a paused, reset or scrubbed state reaches the browsers too.
	adapter.PublishWebState(*model, *data);
	return false;
}

void StudioAdapter::ApplyModelEdits(mjModel &model, mjData &data)
{
	// Runs on every update while a model is bound, paused or not, and never inside mj_step. Studio steps after
	// all do_update hooks, so a batch submitted before RequestPause(false) is applied before the first step that
	// follows the unpause. Plugin edits are not gated on the Active role.
	const auto completed = core_.ApplyPendingModelEdits(model, data);
	bool applied         = false;
	for (const auto &batch : completed) {
		if (batch.result.ok) {
			applied = true;
			backend_.ControlLogWarn("Model edit batch " + std::to_string(batch.id) + " applied (" +
			                        std::to_string(batch.result.edit_count) + " edits)");
		} else {
			backend_.ControlLogError("Model edit batch " + std::to_string(batch.id) + " rejected: " + batch.result.reason);
		}
	}
	if (applied) {
		backend_.OnModelEdited();
		// mj_setConst leaves kinematics and the mass matrix computed at qpos0, not at the live pose. Paused, no step
		// refreshes them before viewers and sensors read, so refresh here.
		mj_forward(&model, &data);
	}
}

void StudioAdapter::PrepareSpec(mjSpec *spec)
{
	StudioControlBackend::PhysicsScope scope;
	auto &adapter = Self();
	adapter.backend_.SetRecompileSpec(spec);
	try {
		adapter.core_.PrepareRecompile();
	} catch (...) {
		adapter.backend_.SetRecompileSpec(nullptr);
		throw;
	}
	adapter.backend_.SetRecompileSpec(nullptr);
}

bool StudioAdapter::TakeModelSwap(SpecEditorPlugin * /*self*/, std::vector<std::byte> *mjb)
{
	auto &adapter = Self();
	if (!adapter.backend_.TakeWorldSwap(*mjb)) {
		return false;
	}
	// A live model edit would be lost with the old model: this throws (keeping the prior model) when one is pending.
	PrepareSpec(nullptr);
	return true;
}

bool StudioAdapter::TakeSpecSwap(SpecEditorPlugin * /*self*/, mjSpec *live_spec, mjSpec **staged,
                                 std::vector<std::string> *removed_bodies)
{
	StudioControlBackend::PhysicsScope scope;
	auto &adapter = Self();
	if (!adapter.backend_.TakeAttachRequest()) {
		return false;
	}
	// A model installed from a compiled file has no spec until the host composes one from its description bundle.
	std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> composed(nullptr, &mj_deleteSpec);
	mjSpec *base = live_spec;
	if (base == nullptr) {
		std::string error;
		composed.reset(adapter.backend_.ComposeLiveSpec(error));
		if (!composed) {
			throw std::runtime_error(error.empty() ? "the model has no spec to attach to" : error);
		}
		base = composed.get();
	}
	// Same Prepare as the SpecEditor compile: live model edits must reach the spec that is compiled.
	PrepareSpec(base);
	*staged = adapter.backend_.StageSpecChange(base, *removed_bodies);
	return true;
}

void StudioAdapter::ModelSwapDone(SpecEditorPlugin * /*self*/, const char *error)
{
	auto &adapter = Self();
	if (error != nullptr) {
		adapter.backend_.ControlLogError(std::string("Model swap refused, prior model kept: ") + error);
	}
	adapter.backend_.FinishModelSwap(error);
}

bool StudioAdapter::PreCompile(SpecEditorPlugin * /*self*/, mjSpec *spec, const mjModel * /*model*/,
                               const mjData * /*data*/, const mjvCamera * /*camera*/)
{
	if (!Self().recompile_requested_.exchange(false)) {
		return false;
	}
	PrepareSpec(spec);
	return true;
}

void StudioAdapter::PreEditorCompile(SpecEditorPlugin * /*self*/, mjSpec *spec)
{
	PrepareSpec(spec);
}

void StudioAdapter::PostCompile(SpecEditorPlugin * /*self*/, const mjSpec * /*spec*/, const mjModel *model,
                                mjData *data)
{
	StudioControlBackend::PhysicsScope scope;
	auto &adapter = Self();
	// The recompiled model replaces the old one, so the old plugins must not run again.
	adapter.core_.QuiescePlugins();
	adapter.core_.ClearPendingModelEdits("model generation changed (model recompiled)");
	adapter.model_generation_ = ModelGeneration(adapter.model_generation_.value() + 1);
	// A pending DoUpdate rebind would bind the same generation a second time.
	adapter.rebind_pending_ = false;
	adapter.BindOffscreen(*model);
	if (adapter.web_publisher_ != nullptr) {
		adapter.web_publisher_->OnModelLoaded(model);
	}
	// Studio hands the live, mutable model out as const here.
	auto *live_model  = const_cast<mjModel *>(model);
	const auto result = [&] {
		middleware::ScopedDofWriteWindow window(adapter.core_, *live_model, adapter.model_generation_,
		                                        middleware::DofWriteWindowKind::kLoad);
		return adapter.core_.AfterRecompile(live_model, data, adapter.model_generation_);
	}();
	adapter.backend_.ControlLogDebug(
	    "Model recompiled: generation=" + std::to_string(adapter.model_generation_.value()) +
	    ", adapters=" + std::to_string(result.plugins.statistics.size()) +
	    ", failures=" + std::to_string(result.plugins.failures.size()));
	for (const auto &failure : result.plugins.failures) {
		adapter.backend_.ControlLogError("Plugin '" + failure.name + "' of type '" + failure.type +
		                                 "' failed: " + failure.error);
	}
	// post_editor_compile runs before model_swap_done; stash failures so FinishModelSwap can fail Attach/Detach.
	if (!result.plugins.failures.empty() && adapter.backend_.HasInFlightAttach()) {
		std::string message = "plugin load failed after model swap:";
		for (const auto &failure : result.plugins.failures) {
			message += " '" + failure.name + "' (" + failure.type + "): " + failure.error + ";";
		}
		adapter.backend_.RecordInFlightAttachPluginFailures(std::move(message));
	}
	if (result.options_error) {
		adapter.backend_.ControlLogError("Runtime Options rejected after recompile: " + result.options_error->message);
	}
	adapter.backend_.OnModelBound(const_cast<mjModel *>(model), data);
}

void StudioAdapter::PreStep(ModelPlugin * /*self*/, const mjModel *model, mjData *data)
{
	auto &adapter = Self();
	// Another ModelPlugin's do_update may have changed the state after ours.
	adapter.time_policy_.OnUpdate(*model, *data);
	adapter.step_geom_pair_lease_.reset();
	adapter.step_collision_arm_ = {};
	if (auto lease = adapter.core_.GeomPairs().Acquire()) {
		adapter.step_collision_arm_.consumer     = &lease->Consumer();
		adapter.step_collision_arm_.can_suppress = lease->CanSuppress();
		adapter.step_geom_pair_lease_.emplace(std::move(*lease));
		CollisionOverride::Arm(&adapter.step_collision_arm_);
	} else {
		CollisionOverride::Disarm();
	}
	// Passive and Control run inside mj_step (after passive forces, before actuation), so plugins see current
	// derived state and their qfrc_passive additions are not recomputed away.
	mjcb_passive     = &StudioAdapter::PassiveInStep;
	mjcb_control     = &StudioAdapter::ControlInStep;
	stepping_adapter = &adapter;
}

void StudioAdapter::PostStep(ModelPlugin * /*self*/, const mjModel *model, mjData *data)
{
	stepping_adapter = nullptr;
	CollisionOverride::Disarm();
	StudioControlBackend::PhysicsScope scope;
	auto &adapter = Self();
	adapter.step_geom_pair_lease_.reset();
	adapter.step_collision_arm_ = {};
	// Passive and Control catch the reset of a diverged step first. MuJoCo skips both callbacks when springs,
	// dampers and actuation are disabled; then only this catches it.
	if (adapter.time_policy_.OnStep(*data)) {
		adapter.core_.ResetPlugins(adapter.model_generation_);
	}
	{
		// Studio hands the live, mutable model out as const; only Core sees it, and only while LastStage runs.
		middleware::ScopedDofWriteWindow window(adapter.core_, *const_cast<mjModel *>(model), adapter.model_generation_,
		                                        middleware::DofWriteWindowKind::kLastStage);
		adapter.core_.DispatchLastStage(adapter.model_generation_, model, data);
	}
	const auto offscreen = adapter.offscreen_.Submit(*data);
	if (!offscreen.ok() && offscreen.code != adapter.last_offscreen_error_) {
		adapter.backend_.ControlLogError("Offscreen render submit failed: " + offscreen.message);
	}
	adapter.last_offscreen_error_ = offscreen.code;
	adapter.backend_.OnStepCompleted();
	adapter.PublishWebState(*model, *data);
}

void StudioAdapter::PostReset(ModelPlugin * /*self*/, const mjModel *model, mjData *data)
{
	StudioControlBackend::PhysicsScope scope;
	auto &adapter = Self();
	adapter.time_policy_.OnReset(*data);
	adapter.core_.ResetPlugins(adapter.model_generation_);
	adapter.PublishWebState(*model, *data);
}

void StudioAdapter::PublishWebState(const mjModel &model, const mjData &data)
{
	if (web_publisher_ != nullptr) {
		web_publisher_->Capture(model, data, web::Clock::now());
	}
}

void StudioAdapter::ResetIfResetInStep(mjData &data)
{
	// MuJoCo resets diverged data inside mj_step and runs mj_forward on it again, so plugins must be reset and
	// see the kept time before they compute on the reset state.
	if (time_policy_.OnInStep(data)) {
		core_.ResetPlugins(model_generation_);
	}
}

void StudioAdapter::PassiveInStep(const mjModel *model, mjData *data)
{
	if (stepping_adapter != nullptr) {
		StudioControlBackend::PhysicsScope scope;
		stepping_adapter->ResetIfResetInStep(*data);
		stepping_adapter->core_.DispatchPassive(stepping_adapter->model_generation_, model, data);
	}
}

void StudioAdapter::ControlInStep(const mjModel *model, mjData *data)
{
	if (stepping_adapter != nullptr) {
		StudioControlBackend::PhysicsScope scope;
		stepping_adapter->ResetIfResetInStep(*data);
		stepping_adapter->core_.DispatchControl(stepping_adapter->model_generation_, model, data);
	}
}

} // namespace mujoco_nexus::studio
