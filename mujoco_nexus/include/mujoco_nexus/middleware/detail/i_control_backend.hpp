#pragma once

#include <mujoco/mujoco.h>

#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>

#include <mujoco_nexus/simulation_control_state.hpp>
#include <mujoco_nexus/simulation_info.hpp>
#include <mujoco_nexus/world_placement.hpp>

namespace mujoco_nexus::middleware {

/**
 * INTERNAL host-side collaboration interface between the physics host (the Studio backend) and MiddlewareCore.
 *
 * NOT a flavor port: the only flavor outbound ports are IConfigSource and ITimePublisher. ROS adapters
 * must never implement or depend on this interface; they call MiddlewareCore. It exists so the Core can
 * host the Simulation Control API rules without linking the physics owner.
 *
 * The Core owns the decision rules (Loading Window, admin_hash, step admission checks, Runtime Options
 * epoch). The host owns the mechanics: physics lock, control state, model and queues.
 * Physics step ownership stays on the host.
 */
class IControlBackend
{
public:
	virtual ~IControlBackend() = default;

	/// Runs func under the (recursive) physics-thread mutex.
	virtual void ControlWithPhysicsLock(const std::function<void()> &func) = 0;
	virtual std::uint64_t ControlAdmissionEpoch() const                    = 0;
	virtual SimulationControlSnapshot ControlSnapshot() const              = 0;
	/// Active model options, or nullptr when no model is loaded. Call under the physics lock.
	virtual mjOption *ControlModelOption()                                   = 0;
	virtual bool ControlHasModel() const                                     = 0;
	virtual void ControlNotifySettingsChanged()                              = 0;
	virtual bool ControlVerifyAdminHash(const std::string &hash)             = 0;
	virtual void ControlSetPaused(bool paused, bool notify_settings_changed) = 0;
	virtual void ControlSetAdminHash(const std::string &hash)                = 0;
	virtual std::string ControlAdminHash() const                             = 0;
	virtual bool ControlEvalMode() const                                     = 0;
	virtual bool ControlOnPhysicsThread() const                              = 0;
	/// Blocks until physics released its lock after a pause; false on timeout.
	virtual bool ControlWaitPhysicsQuiescent() = 0;

	virtual bool ControlAdmitManualSteps(int num_steps, ManualStepToken *token)                       = 0;
	virtual ManualStepSnapshot ControlManualStepSnapshot(ManualStepToken token) const                 = 0;
	virtual ManualStepSnapshot ControlWaitManualStepUpdate(ManualStepToken token, int observed) const = 0;
	virtual bool ControlCancelManualSteps(ManualStepToken token)                                      = 0;
	virtual void ControlAcknowledgeManualStep(ManualStepToken token)                                  = 0;

	virtual void ControlRequestReset()  = 0;
	virtual void ControlRequestReload() = 0;
	/// Re-parses the session's world file, composes its robot into it and installs the result while keeping the
	/// running dynamics, returning only once the host decided. Rebuilds exactly world + session robot: plugin
	/// attachments, SpecEditor additions, mocap poses and userdata are not carried over. Throws std::logic_error when
	/// the host has no world+robot session to reload (or cannot wait for the install here), and std::runtime_error
	/// when the world cannot be parsed, composed or compiled, or the host refuses the install (state that cannot be
	/// carried over, a pending live model edit). The prior model then stays.
	virtual void ControlRequestReloadWorld() = 0;
	/// Reload world for the non-empty world file `world_path`: the session's cached robot is composed into it, at
	/// `placement` or, unset, at the world's spawn_frame. Same install contract and failures as
	/// ControlRequestReloadWorld, plus std::invalid_argument for an empty or non-file `world_path` and an unusable
	/// placement. Only once the host installed the result does the session switch to this world and placement, so a
	/// later empty Reload world rebuilds it; on any failure the session stays as it was.
	virtual void ControlRequestReloadWorldFromPath(const std::string &world_path,
	                                               const std::optional<WorldPlacement> &placement) = 0;
	virtual void ControlRequestShutdown()                                                          = 0;
	/// 0 ready, 1 a model load is in flight.
	virtual int ControlOperationalStatus() = 0;
	/// Throws std::logic_error when the host does not track its model's origin or speed.
	virtual HostLoadInfo ControlHostLoadInfo() const                   = 0;
	virtual std::size_t ControlMaxModelStringLength() const            = 0;
	virtual void ControlQueueModelStringLoad(const std::string &model) = 0;
	/// Copies last load error (if buffer given) and returns whether the model is valid.
	virtual bool ControlLoadResult(char *load_error, int error_sz) = 0;

	/// Before a SpecEditor recompile, under the physics lock: carries live model changes into the spec the
	/// recompile compiles from. Must not overwrite spec edits. Throws (after ControlLogError) when it cannot.
	virtual void ControlCopyBackToSpec() = 0;

	/// Attach/Detach mutate the live model on the host. Core has already verified the admin hash. Each throws
	/// std::logic_error when the host cannot attach or detach, and std::runtime_error when the request fails, in
	/// which case the prior model stays.
	/// Attaches the model described by an MJCF string under `parent_name`; returns the attached root body name.
	virtual std::string ControlAttachFromString(const std::string &mjcf, const std::string &parent_name) = 0;
	/// Same as ControlAttachFromString for an MJCF/URDF file at `path`.
	virtual std::string ControlAttachFromPath(const std::string &path, const std::string &parent_name) = 0;
	/// Same as ControlAttachFromString for an in-process spec. Does not take ownership of `child`.
	virtual std::string ControlAttachFromSpec(mjSpec *child, const std::string &parent_name) = 0;
	/// Removes the body named `body_name` and its subtree.
	virtual void ControlDetachBody(const std::string &body_name) = 0;

	/// Sets the real-time factor the physics loop is paced at: 0 = unbound (as fast as possible), any other value an
	/// exact multiple of real time (above 1 allowed). Throws std::invalid_argument for a negative, non-finite or
	/// unrepresentable factor (the prior factor stays), std::logic_error when the host cannot pace (or the caller
	/// is the physics thread, which the host cannot wait on), and std::runtime_error when the host does not apply it
	/// in time. Never silently clamps.
	virtual void ControlSetRealTimeFactor(double factor) = 0;
	/// The factor last applied by ControlSetRealTimeFactor (0 = unbound). Throws std::logic_error when the host
	/// has none.
	virtual double ControlRealTimeFactor() const = 0;

	/// Off the physics thread: runs `read` under the physics lock with the live model and data. Throws
	/// std::runtime_error when none is bound (loading or empty) or the physics thread does not take it in time, and
	/// std::logic_error when the host cannot do this.
	virtual void ControlReadModel(const std::function<void(const mjModel &, const mjData &)> &read) = 0;
	/// Off the physics thread: runs `apply` once on the physics thread with the live model and data, between steps.
	/// It must check everything before it writes (nothing undoes a partial write); what it throws reaches the caller.
	/// Throws std::runtime_error when none is bound or the physics thread does not take it in time (then `apply`
	/// never runs), and std::logic_error inside a physics callback or when the host cannot do this.
	virtual void ControlApplyDataEdits(std::function<void(mjModel *, mjData *)> apply) = 0;
	/// Like ControlApplyDataEdits, for an apply that writes model values: they are marked edited so the next recompile
	/// carries them into the spec instead of reverting them.
	virtual void ControlApplyModelEdits(std::function<void(mjModel *, mjData *)> apply) = 0;
	/// Off the physics thread: runs `edit` on a copy of the live spec, compiles the copy and installs it with the
	/// running dynamics carried over by name, returning once the host decided and the new model is bound. `edit` must
	/// throw before it modifies the spec when it cannot apply. Throws std::runtime_error when the host refuses (the
	/// prior model, spec and dynamics stay) and std::logic_error when the host cannot do this.
	virtual void ControlEditSpec(const std::function<void(mjSpec &)> &edit) = 0;

	virtual void ControlLogDebug(const std::string &message) = 0;
	virtual void ControlLogWarn(const std::string &message)  = 0;
	virtual void ControlLogError(const std::string &message) = 0;
};

} // namespace mujoco_nexus::middleware
