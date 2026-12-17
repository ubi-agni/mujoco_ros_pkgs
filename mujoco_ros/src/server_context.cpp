#include <mujoco_nexus/ros/server_context.hpp>

#include <mujoco_nexus/middleware/middleware_core.hpp>

#include <algorithm>
#include <stdexcept>

namespace mujoco_nexus::ros {

OffscreenCameraHandle::OffscreenCameraHandle(rendering::OffscreenHost &host, std::string camera_name,
                                             std::chrono::nanoseconds cadence, rendering::PlaneMask planes)
    : host_(host)
    , camera_name_(std::move(camera_name))
    , planes_(planes)
    , consumer_(host_.OpenCamera(camera_name_, cadence, planes))
{
}

OffscreenCameraHandle::~OffscreenCameraHandle()
{
	host_.CloseCamera(consumer_);
}

void OffscreenCameraHandle::SetVisualOptions(const mjvOption &options)
{
	host_.SetVisualOptions(consumer_, options);
}

void OffscreenCameraHandle::SetVisualFlag(int flag, bool enable)
{
	if (flag < 0 || flag >= mjNVISFLAG) {
		throw std::out_of_range("visual flag index out of range");
	}
	auto options        = host_.VisualOptions(consumer_);
	options.flags[flag] = enable ? 1 : 0;
	SetVisualOptions(options);
}

void OffscreenCameraHandle::SetGeomGroup(int group, bool enable)
{
	if (group < 0 || group >= mjNGROUP) {
		throw std::out_of_range("geom group index out of range");
	}
	auto options             = host_.VisualOptions(consumer_);
	options.geomgroup[group] = enable ? 1 : 0;
	SetVisualOptions(options);
}

std::optional<rendering::FrameLease> OffscreenCameraHandle::AcquireLatest(rendering::PlaneKind plane) const
{
	return host_.AcquireLatest(consumer_, plane);
}

ServerContext::ServerContext(std::string name, std::string server_namespace, middleware::MiddlewareCore &core,
                             SensorHub &sensors, rendering::OffscreenHost *offscreen)
    : name_(std::move(name))
    , server_namespace_(std::move(server_namespace))
    , core_(core)
    , control_api_(core)
    , dof_writer_(core)
    , sensors_(sensors)
    , offscreen_(offscreen)
{
}

ModelGeneration ServerContext::model_generation() const
{
	return core_.plugin_model_generation();
}

PluginGeneration ServerContext::plugin_generation() const
{
	return core_.plugin_generation();
}

ModelEditBatchId ServerContext::SubmitModelEditBatch(const ModelEditBatch &batch)
{
	return core_.SubmitModelEditBatch(batch);
}

std::optional<ModelEditBatchResult> ServerContext::PollModelEditBatch(ModelEditBatchId id)
{
	return core_.PollModelEditBatch(id);
}

DofParamHandle ServerContext::claim_dof_param(const std::string &joint, ModelEditField field)
{
	return core_.ClaimDofParam(joint, field);
}

std::string ServerContext::admin_hash() const
{
	return core_.admin_hash();
}

bool ServerContext::eval_mode() const
{
	return core_.eval_mode();
}

std::shared_ptr<const DescriptionSnapshot> ServerContext::description() const
{
	return core_.description();
}

std::unique_ptr<OffscreenCameraHandle> ServerContext::open_offscreen_camera(const std::string &camera_name,
                                                                            std::chrono::nanoseconds cadence,
                                                                            rendering::PlaneMask planes)
{
	if (offscreen_ == nullptr) {
		throw std::logic_error("server '" + name_ + "' has no host-owned offscreen cameras");
	}
	return std::make_unique<OffscreenCameraHandle>(*offscreen_, camera_name, cadence, planes);
}

rendering::FrameStatus
ServerContext::set_offscreen_camera_resolutions(const std::unordered_map<std::string, std::pair<int, int>> &resolutions)
{
	if (offscreen_ == nullptr) {
		throw std::logic_error("server '" + name_ + "' has no host-owned offscreen cameras");
	}
	return offscreen_->SetCameraResolutions(resolutions);
}

void ServerContext::register_static_tf(const StaticTransform &transform)
{
	std::lock_guard<std::mutex> lock(static_tf_mutex_);
	const auto existing = std::find_if(static_tfs_.begin(), static_tfs_.end(), [&](const StaticTransform &recorded) {
		return recorded.child_frame == transform.child_frame;
	});
	if (existing != static_tfs_.end()) {
		*existing = transform;
	} else {
		static_tfs_.push_back(transform);
	}
	PublishStaticTransforms(static_tfs_, transform);
}

} // namespace mujoco_nexus::ros
