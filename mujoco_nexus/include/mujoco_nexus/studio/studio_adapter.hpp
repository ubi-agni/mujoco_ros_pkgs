#pragma once

#include <atomic>
#include <cstddef>
#include <functional>
#include <optional>
#include <vector>

#include <mujoco_nexus/collision_override.hpp>
#include <mujoco_nexus/generation.hpp>
#include <mujoco_nexus/middleware/middleware_core.hpp>
#include <mujoco_nexus/middleware/sim_time_policy.hpp>
#include <mujoco_nexus/rendering/offscreen_host.hpp>
#include <mujoco_nexus/studio/studio_control_backend.hpp>
#include <mujoco_nexus/studio/viewer_registry.hpp>

#include <studio/ux/viewer_role.h>

namespace mujoco::studio {
struct ModelPlugin;
struct SpecEditorPlugin;
} // namespace mujoco::studio

namespace mujoco_nexus::studio {

namespace web {
class WebStatePublisher;
} // namespace web

/**
 * Attaches the Simulation Middleware Core to a Studio App that owns model, data and stepping.
 *
 * Registers one Studio ModelPlugin (and a SpecEditorPlugin) that, per physics update:
 *   - post_model_loaded: quiesces plugins, starts a new Model Generation and binds it to the offscreen host,
 *   - do_update:         rebinds plugins once per Model Generation, applies the sim time policy to state Studio
 *                        restored outside a step (history scrub, step back), drains the Control API into the sim
 *                        control port, and returns false so Studio keeps stepping (pause and pacing stay with Studio),
 *   - pre_step:          applies the sim time policy again, then arms mjcb_passive / mjcb_control, which dispatch
 *                        DispatchPassive / DispatchControl inside Studio's mj_step (paused mj_forward calls do not
 *                        dispatch); when MuJoCo reset diverged data inside the step, they first restore the sim
 *                        time and reset the plugins,
 *   - post_step:         disarms them, publishes the new sim time, DispatchLastStage, submits the step to the
 *                        offscreen host (which may block until the previous render turn ends), then records the step,
 *   - post_reset:        keeps the sim time across Studio's in-place reset and resets the plugins.
 * Sim time goes through middleware::SimTimePolicy, so /clock follows the configured rewind policy.
 * With a web publisher attached, post_model_loaded and the recompile hand it the model, and do_update, post_step and
 * post_reset hand it the live state (it copies and returns; it never waits on browsers).
 * The SpecEditorPlugin is the recompile hook, not a second editor: stock SpecEditor edits go through Studio's own
 * reload, which already ends in post_model_loaded. A recompile requested via RequestRecompile() (or ObjectLauncher)
 * runs pre_compile -> PrepareSpec, then BuildModel(RecompileModel) which calls post_editor_compile -> new Model
 * Generation, offscreen rebind and MiddlewareCore::AfterRecompile. post_compile stays unset so that path does not
 * double-fire AfterRecompile.
 * Reload world uses the same preserve contract for a model composed outside Studio: the plugin's take_model_swap hook
 * polls StudioControlBackend::TakeWorldSwap and Studio installs the compiled model with the running dynamics, then
 * runs post_compile (new Model Generation, rebind). A swap that Studio refuses leaves the old model and generation;
 * model_swap_done reports either outcome to the waiting Reload world caller.
 * Attach goes through the plugin's take_spec_swap hook: the adapter runs the shared Prepare on the live spec, the
 * backend stages a copy with the child attached, and Studio compiles it and installs it with the running dynamics
 * mapped by joint and actuator name (it may add joints and change sizes), then runs post_compile (new Model
 * Generation, rebind, last-applied Runtime Options). A refused attach keeps the old model and generation.
 * Detach takes the same path: the staged copy has the body's subtree deleted, and the names of the deleted bodies tell
 * Studio which joints and actuators may vanish from the migrated state.
 *
 * Studio plugins are registered process-wide and cannot be unregistered, so they are registered once and dispatch to
 * the one adapter that exists at a time; sequential adapters (sequential servers) are fine.
 * The adapter owns the global mjcb_passive / mjcb_control while it exists.
 * The Core needs its ports and a plugin factory attached before construction. Call Shutdown() after LaunchStudio
 * returns.
 */
class StudioAdapter
{
public:
	/// The offscreen host must outlive the adapter. `sim_time_rewind` selects the SimTimePolicy mode.
	/// `allow_web_active` lets Web viewers hold Active (the host default); false keeps Web Passive-only.
	StudioAdapter(middleware::MiddlewareCore &core, StudioControlBackend &backend, rendering::OffscreenHost &offscreen,
	              bool sim_time_rewind, bool allow_web_active = true);
	~StudioAdapter();

	StudioAdapter(const StudioAdapter &)            = delete;
	StudioAdapter &operator=(const StudioAdapter &) = delete;

	/// For LauncherConfig::on_app_ready.
	void AttachSimControl(mujoco::studio::SimControl &port);
	/// Close PluginHandle admission and drain active handle callbacks before Studio teardown starts.
	void CloseHandleAdmission();
	/// Before LaunchStudio; the publisher must outlive LaunchStudio.
	void AttachWebPublisher(web::WebStatePublisher &publisher) { web_publisher_ = &publisher; }
	/// Clears the publisher pointer so a local publisher can be destroyed before the adapter.
	void DetachWebPublisher() { web_publisher_ = nullptr; }
	void Shutdown();
	/// The one registry for this host. The in-process Studio window registers as the native viewer at construction.
	ViewerRegistry &Viewers() { return viewers_; }
	ViewerConnectionId NativeViewerId() const { return native_viewer_; }
	/// The host guard for viewer `id`'s UI context; with NativeViewerId() it is LauncherConfig::may_mutate. Every call
	/// takes a fresh lease for `id`, so it denies as soon as that viewer is not Active, and always for an id the
	/// registry does not know. Does not cover plugin, ROS, Python or Control API edits, which are not viewer actions.
	std::function<bool()> ViewerMutationGuard(ViewerConnectionId id);
	/// The role shown in viewer `id`'s UI; with NativeViewerId() it backs LauncherConfig::viewer_role. Reflects the
	/// registry on every call; a viewer the registry does not know reads as Passive.
	mujoco::studio::ViewerRoleStatus ViewerRoleStatus(ViewerConnectionId id) const;
	/// For LauncherConfig::on_native_ui_settled. A headless host has no UI anyone can drive, so its native viewer
	/// leaves the registry and the Active slot stays vacant for the first Web `/ui` (Registering it as a Passive
	/// native would still count as a native viewer and keep that first `/ui` Passive). A visible native viewer
	/// keeps the Active role it got at construction.
	void NativeUiSettled(bool visible);
	/// For LauncherConfig::take_control. Takes a vacant slot; when an Active Web viewer holds it, steals it (Native
	/// over Web). The registry decides and never lets Native steal from Native.
	bool NativeViewerTakeControl();
	/// Any thread: Studio recompiles its model in place on its next update.
	void RequestRecompile() { recompile_requested_ = true; }

private:
	static void RegisterWithStudio();
	static bool PreCompile(mujoco::studio::SpecEditorPlugin *self, mjSpec *spec, const mjModel *model,
	                       const mjData *data, const mjvCamera *camera);
	static void PreEditorCompile(mujoco::studio::SpecEditorPlugin *self, mjSpec *spec);
	static void PrepareSpec(mjSpec *spec);
	static bool TakeModelSwap(mujoco::studio::SpecEditorPlugin *self, std::vector<std::byte> *mjb);
	static bool TakeSpecSwap(mujoco::studio::SpecEditorPlugin *self, mjSpec *live_spec, mjSpec **staged,
	                         std::vector<std::string> *removed_bodies);
	static void ModelSwapDone(mujoco::studio::SpecEditorPlugin *self, const char *error);
	static void PostCompile(mujoco::studio::SpecEditorPlugin *self, const mjSpec *spec, const mjModel *model,
	                        mjData *data);
	static void PostModelLoaded(mujoco::studio::ModelPlugin *self, const mjModel *model, const char *model_path);
	static bool DoUpdate(mujoco::studio::ModelPlugin *self, mjModel *model, mjData *data);
	static void PreStep(mujoco::studio::ModelPlugin *self, const mjModel *model, mjData *data);
	static void PostStep(mujoco::studio::ModelPlugin *self, const mjModel *model, mjData *data);
	static void PostReset(mujoco::studio::ModelPlugin *self, const mjModel *model, mjData *data);
	void BindOffscreen(const mjModel &model);
	/// Physics thread, from DoUpdate: applies queued plugin model edits and refreshes derived state.
	void ApplyModelEdits(mjModel &model, mjData &data);
	void ResetIfResetInStep(mjData &data);
	/// Physics lock held.
	void PublishWebState(const mjModel &model, const mjData &data);
	static void PassiveInStep(const mjModel *model, mjData *data);
	static void ControlInStep(const mjModel *model, mjData *data);

	static constexpr ViewerConnectionId native_viewer_ = 1;
	ViewerRegistry viewers_;

	middleware::MiddlewareCore &core_;
	StudioControlBackend &backend_;
	rendering::OffscreenHost &offscreen_;

	// Physics lock held.
	middleware::SimTimePolicy time_policy_;
	ModelGeneration model_generation_;
	bool rebind_pending_ = false;
	std::atomic<bool> recompile_requested_{ false };
	/// Edge-trigger for Active-lease deny breadcrumbs (-1 unset, 0 denied, 1 allowed).
	std::atomic<int> last_mutation_guard_state_{ -1 };
	rendering::FrameStatusCode last_offscreen_error_ = rendering::FrameStatusCode::kOk;
	web::WebStatePublisher *web_publisher_           = nullptr;
	/// Held across mj_step so collision workers can consult the geom-pair consumer.
	std::optional<GeomPairBinding::Lease> step_geom_pair_lease_;
	CollisionArm step_collision_arm_;
};

} // namespace mujoco_nexus::studio
