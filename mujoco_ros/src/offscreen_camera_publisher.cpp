#include <mujoco_nexus/ros/offscreen_camera_publisher.hpp>

#include <mujoco_nexus/ros/common_types.hpp>
#include <mujoco_nexus/ros/logging.hpp>

#include <exception>
#include <optional>
#include <stdexcept>
#include <unordered_map>
#include <utility>

namespace mujoco_nexus::ros {

namespace {

constexpr rendering::PlaneKind kPlanes[] = { rendering::PlaneKind::kRgb, rendering::PlaneKind::kDepth,
	                                          rendering::PlaneKind::kSegmentation };

} // namespace

std::vector<ServerCamera> DescribeServerCameras(const mjModel &model)
{
	std::vector<ServerCamera> cameras;
	int unnamed = 0;
	for (int index = 0; index < model.ncam; ++index) {
		ServerCamera camera;
		// Same naming as the offscreen host's camera registry.
		const char *name      = mj_id2name(&model, mjOBJ_CAMERA, index);
		camera.name           = name != nullptr ? std::string(name) : "unnamed_cam_" + std::to_string(unnamed++);
		const char *body_name = mj_id2name(&model, mjOBJ_BODY, model.cam_bodyid[index]);
		if (body_name == nullptr) {
			throw std::invalid_argument("camera '" + camera.name + "' has an unnamed parent body, so it has no TF frame");
		}
		camera.body_frame = body_name;
		for (int axis = 0; axis < 3; ++axis) {
			camera.position[axis] = model.cam_pos[3 * index + axis];
		}
		for (int component = 0; component < 4; ++component) {
			camera.orientation[component] = model.cam_quat[4 * index + component];
		}
		camera.width    = model.vis.global.offwidth;
		camera.height   = model.vis.global.offheight;
		camera.fovy_deg = model.cam_fovy[index];
		cameras.push_back(std::move(camera));
	}
	return cameras;
}

OffscreenCameraPublisher::OffscreenCameraPublisher(ServerContext &context, SinkFactory make_sink,
                                                   std::chrono::milliseconds poll_period)
    : context_(context), make_sink_(std::move(make_sink)), poll_period_(poll_period)
{
	if (!make_sink_) {
		throw std::invalid_argument("OffscreenCameraPublisher requires a sink factory");
	}
}

OffscreenCameraPublisher::~OffscreenCameraPublisher()
{
	{
		std::lock_guard<std::mutex> lock(stop_mutex_);
		stop_ = true;
	}
	stop_changed_.notify_all();
	if (worker_.joinable()) {
		worker_.join();
	}
	cameras_.clear();
	sink_.reset();
}

bool OffscreenCameraPublisher::Load(const mjModel *model, mjData * /*data*/, std::string &error)
{
	if (worker_.joinable()) {
		error = "OffscreenCameraPublisher is loaded once per Plugin Generation";
		return false;
	}
	const auto start = Clock::now();
	std::vector<ServerCamera> cameras;
	try {
		cameras = DescribeServerCameras(*model);
	} catch (const std::exception &e) {
		error = e.what();
		return false;
	}
	sink_ = make_sink_();
	std::unordered_map<std::string, std::pair<int, int>> resolutions;
	for (auto &camera : cameras) {
		context_.register_static_tf(
		    StaticTransform{ camera.body_frame, camera.name + "_link", camera.position, camera.orientation });
		// ROS optical frame convention (z forward, y down) from MuJoCo's camera frame (-z forward, y up).
		context_.register_static_tf(StaticTransform{
		    camera.name + "_link", camera.name + "_optical_frame", { 0.0, 0.0, 0.0 }, { 0.0, -1.0, 0.0, 0.0 } });
		Published published;
		published.stream = sink_->Advertise(camera);
		resolutions.emplace(camera.name, std::make_pair(camera.width, camera.height));
		published.camera = std::move(camera);
		cameras_.push_back(std::move(published));
	}
	try {
		const auto status = context_.set_offscreen_camera_resolutions(resolutions);
		if (!status.ok()) {
			error = status.message.empty() ? "offscreen camera resolution update failed" : status.message;
			cameras_.clear();
			sink_.reset();
			return false;
		}
	} catch (const std::exception &e) {
		error = e.what();
		cameras_.clear();
		sink_.reset();
		return false;
	}
	load_time_ = Seconds(Clock::now() - start).count();
	if (!cameras_.empty()) {
		worker_ = std::thread(&OffscreenCameraPublisher::Run, this);
	}
	return true;
}

PluginStat OffscreenCameraPublisher::Statistics() const
{
	PluginStat stat;
	stat.name      = name_;
	stat.type      = type_;
	stat.load_time = load_time_;
	return stat;
}

void OffscreenCameraPublisher::Run()
{
	std::unique_lock<std::mutex> lock(stop_mutex_);
	while (!stop_) {
		lock.unlock();
		for (std::size_t index = 0; index < cameras_.size(); ++index) {
			Refresh(cameras_[index], index);
		}
		lock.lock();
		stop_changed_.wait_for(lock, poll_period_, [this] { return stop_; });
	}
}

void OffscreenCameraPublisher::Refresh(Published &published, std::size_t index)
{
	const auto wanted = published.stream.planes & sink_->SubscribedPlanes(index);
	if (wanted != published.open_planes) {
		published.handle.reset();
		published.open_planes = rendering::PlaneMask::kNone;
		if (wanted != rendering::PlaneMask::kNone) {
			try {
				published.handle = context_.open_offscreen_camera(published.camera.name, published.stream.cadence, wanted);
				published.open_planes = wanted;
				published.open_failed = false;
			} catch (const std::exception &e) {
				if (!published.open_failed) {
					MJR_ERROR_STREAM("Offscreen camera '" << published.camera.name << "' cannot be published: " << e.what());
				}
				published.open_failed = true;
				return;
			}
		}
	}
	if (!published.handle) {
		return;
	}
	for (const auto plane : kPlanes) {
		if (!HasPlane(published.open_planes, plane)) {
			continue;
		}
		std::optional<rendering::FrameLease> lease;
		try {
			lease = published.handle->AcquireLatest(plane);
		} catch (const std::exception &e) {
			MJR_ERROR_STREAM("Offscreen camera '" << published.camera.name << "' stopped publishing: " << e.what());
			published.handle.reset();
			published.open_planes = rendering::PlaneMask::kNone;
			published.open_failed = true;
			return;
		}
		auto &last = published.last_capture[static_cast<std::size_t>(plane)];
		if (!lease || lease->capture_id() == last) {
			continue;
		}
		last = lease->capture_id();
		sink_->Publish(index, plane, *lease);
	}
}

} // namespace mujoco_nexus::ros
