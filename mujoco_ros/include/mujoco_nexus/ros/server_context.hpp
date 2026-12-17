#pragma once

#include <mujoco_nexus/description_snapshot.hpp>
#include <mujoco_nexus/dof_param.hpp>
#include <mujoco_nexus/generation.hpp>
#include <mujoco_nexus/model_edit_batch.hpp>
#include <mujoco_nexus/plugin_control_api.hpp>
#include <mujoco_nexus/rendering/offscreen_host.hpp>

#include <array>
#include <chrono>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace mujoco_nexus::middleware {
class MiddlewareCore;
} // namespace mujoco_nexus::middleware

namespace mujoco_nexus::ros {

class SensorHub;

/// A fixed transform from `parent_frame` to `child_frame`. The quaternion is in MuJoCo order (w, x, y, z).
struct StaticTransform
{
	std::string parent_frame;
	std::string child_frame;
	std::array<double, 3> position{};
	std::array<double, 4> orientation{ 1.0, 0.0, 0.0, 0.0 };
};

/// One open consumer of a host-owned offscreen camera. Destruction closes it, which ends its render demand.
class OffscreenCameraHandle
{
public:
	/// Throws like OffscreenHost::OpenCamera. The host must outlive the handle.
	OffscreenCameraHandle(rendering::OffscreenHost &host, std::string camera_name, std::chrono::nanoseconds cadence,
	                      rendering::PlaneMask planes);
	~OffscreenCameraHandle();

	OffscreenCameraHandle(const OffscreenCameraHandle &)            = delete;
	OffscreenCameraHandle &operator=(const OffscreenCameraHandle &) = delete;

	const std::string &camera_name() const { return camera_name_; }
	rendering::PlaneMask planes() const { return planes_; }
	/// Visual options for this consumer's renders. Throws std::logic_error when another open consumer of the camera
	/// would then render with different options (a camera serves one option set).
	void SetVisualOptions(const mjvOption &options);
	/// Throws std::out_of_range for `flag` outside [0, mjNVISFLAG).
	void SetVisualFlag(int flag, bool enable);
	/// Throws std::out_of_range for `group` outside [0, mjNGROUP).
	void SetGeomGroup(int group, bool enable);
	/// Latest rendered frame of `plane`, if any. Throws std::logic_error once the host bound another model.
	std::optional<rendering::FrameLease> AcquireLatest(rendering::PlaneKind plane) const;

private:
	rendering::OffscreenHost &host_;
	std::string camera_name_;
	rendering::PlaneMask planes_;
	rendering::OffscreenHost::Consumer consumer_;
};

/**
 * What a Simulation Server hands to its plugins. Non-owning: the server keeps everything it refers to alive while
 * plugins exist, and a plugin must not use it after its Plugin Generation is quiesced.
 *
 * Plugins run on the physics thread inside the step (Control/Passive from mjcb_control/mjcb_passive, LastStage after
 * the step). Model and data reach them only through those callbacks; there is deliberately no model/data getter, no
 * physics lock and no way to run work on the physics thread from elsewhere.
 *
 * A flavor subclass adds the middleware handles (node, executor, parameters) and publishes the static transforms.
 */
class ServerContext
{
public:
	/// `offscreen` is null on a server without host-owned offscreen cameras.
	ServerContext(std::string name, std::string server_namespace, middleware::MiddlewareCore &core, SensorHub &sensors,
	              rendering::OffscreenHost *offscreen);
	virtual ~ServerContext() = default;

	ServerContext(const ServerContext &)            = delete;
	ServerContext &operator=(const ServerContext &) = delete;

	const std::string &name() const { return name_; }
	const std::string &server_namespace() const { return server_namespace_; }
	/// Generations of the current plugin bind; valid from inside a plugin's Load onwards.
	ModelGeneration model_generation() const;
	PluginGeneration plugin_generation() const;
	/// Simulation Control API and Runtime Options requests; see PluginControlApi for what is applied when.
	PluginControlApi &control_api() { return control_api_; }
	std::string admin_hash() const;
	bool eval_mode() const;
	/// The URDF/SRDF (after inject handlers) and attach prefix of the session's startup description, or null when the
	/// session did not start from a description bundle. Valid from `Load` of the current Model Generation; needs no
	/// lock and is not refreshed by a world reload or a spec recompile. It is also not cleared when a viewer later
	/// loads a different model by hand, so a plugin that cares must check the live model (for example joint names)
	/// before trusting it. Holds regardless of a robot-cache hit, so never rely on
	/// ExtendedParams handlers having run to learn the description; parse your own tags from these texts.
	std::shared_ptr<const DescriptionSnapshot> description() const;
	/// Queues a name-keyed batch of compiled-model edits; never blocks and never touches the model. Core applies it
	/// atomically on the physics thread between steps (also while paused). Not gated on an Active viewer.
	ModelEditBatchId SubmitModelEditBatch(const ModelEditBatch &batch);
	/// nullopt while the batch is still pending; afterwards the outcome (ok=false carries the reason). The completed
	/// result is returned once; polling the id again throws std::invalid_argument.
	std::optional<ModelEditBatchResult> PollModelEditBatch(ModelEditBatchId id);
	/// Claims the damping or frictionloss of `joint` for hot-path writes through dof_param_writer(). Call it from
	/// `Load`, where `set` may also seed the first step; later `set`s belong in LastStage (one step ahead of Control and
	/// Passive, which cannot write). While claimed, batches touching the same key are rejected, and a pending batch on
	/// it blocks the claim. Throws on an unknown joint, any field but kDofDamping/kDofFrictionloss, a duplicate claim,
	/// a pending batch or a call outside `Load`. The claim ends with the Plugin Generation.
	DofParamHandle claim_dof_param(const std::string &joint, ModelEditField field);
	DofParamWriter &dof_param_writer() { return dof_writer_; }
	/// Registry for plugin-owned sensor streams.
	SensorHub &sensors() const { return sensors_; }

	/// Opens a demand-gated consumer of a camera of the bound model. Throws std::logic_error when the server has no
	/// host-owned offscreen cameras or no bound model, std::invalid_argument for an unknown camera or empty planes.
	std::unique_ptr<OffscreenCameraHandle>
	open_offscreen_camera(const std::string &camera_name, std::chrono::nanoseconds cadence, rendering::PlaneMask planes);
	/// Forwards to OffscreenHost::SetCameraResolutions. Throws when the server has no host-owned offscreen cameras.
	rendering::FrameStatus
	set_offscreen_camera_resolutions(const std::unordered_map<std::string, std::pair<int, int>> &resolutions);
	/// Records `transform`; a repeated child frame replaces the earlier entry. The flavor publishes the full set.
	void register_static_tf(const StaticTransform &transform);

protected:
	/// Called after each registration with the full recorded set and the transform just registered, serialized.
	virtual void PublishStaticTransforms(const std::vector<StaticTransform> &transforms,
	                                     const StaticTransform &registered) = 0;

private:
	std::string name_;
	std::string server_namespace_;
	middleware::MiddlewareCore &core_;
	PluginControlApi control_api_;
	DofParamWriter dof_writer_;
	SensorHub &sensors_;
	rendering::OffscreenHost *offscreen_;

	std::mutex static_tf_mutex_;
	std::vector<StaticTransform> static_tfs_;
};

} // namespace mujoco_nexus::ros
