#pragma once

#include <mujoco/mujoco.h>

#include <mujoco_nexus/plugin_adapter.hpp>
#include <mujoco_nexus/rendering/camera_descriptor.hpp>
#include <mujoco_nexus/rendering/frame_boundary.hpp>
#include <mujoco_nexus/ros/server_context.hpp>

#include <array>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace mujoco_nexus::ros {

/// A camera of the bound model, as the offscreen host renders it.
struct ServerCamera
{
	std::string name;
	/// Name of the parent body: the TF parent of `<name>_link`.
	std::string body_frame;
	std::array<double, 3> position{};
	std::array<double, 4> orientation{ 1.0, 0.0, 0.0, 0.0 };
	int width       = 0;
	int height      = 0;
	double fovy_deg = 0.0;
};

/// Throws std::invalid_argument for a camera whose parent body has no name.
std::vector<ServerCamera> DescribeServerCameras(const mjModel &model);

/// Flavor half of the camera publisher: configuration, publishers and subscriber counts.
class CameraStreamSink
{
public:
	struct Stream
	{
		/// Planes this camera publishes; none disables it.
		rendering::PlaneMask planes = rendering::PlaneMask::kNone;
		/// Simulation-time period between renders.
		std::chrono::nanoseconds cadence{ 0 };
	};

	virtual ~CameraStreamSink() = default;
	/// Load, once per camera in model order, before publication starts. May set `camera.width` / `height` from
	/// `cam_config` (fallback stays the caller's values, normally offwidth x offheight).
	virtual Stream Advertise(ServerCamera &camera) = 0;
	/// Publication thread. Planes of camera `index` that currently have a subscriber.
	virtual rendering::PlaneMask SubscribedPlanes(std::size_t index) const = 0;
	/// Publication thread. Publishes one rendered plane of camera `index`.
	virtual void Publish(std::size_t index, rendering::PlaneKind plane, const rendering::FrameLease &lease) = 0;
};

/**
 * Built-in adapter of a server with host-owned offscreen cameras. One instance per Plugin Generation.
 *
 * Load registers `<body> -> <cam>_link -> <cam>_optical_frame` on the context and advertises every camera through the
 * sink. A publication thread then keeps one open camera per camera with subscribers, covering exactly the subscribed
 * planes, and publishes the latest capture once per poll. Without subscribers no camera is open, so the host renders
 * nothing. Physics waits for a render turn still in flight, but captures that complete between two polls are skipped:
 * a cadence faster than the poll period publishes at the poll rate.
 */
class OffscreenCameraPublisher final : public IPluginAdapter
{
public:
	using SinkFactory = std::function<std::unique_ptr<CameraStreamSink>()>;

	OffscreenCameraPublisher(ServerContext &context, SinkFactory make_sink,
	                         std::chrono::milliseconds poll_period = std::chrono::milliseconds(5));
	/// Stops publication before the cameras and the sink go away.
	~OffscreenCameraPublisher() override;

	OffscreenCameraPublisher(const OffscreenCameraPublisher &)            = delete;
	OffscreenCameraPublisher &operator=(const OffscreenCameraPublisher &) = delete;

	const std::string &Name() const override { return name_; }
	const std::string &Type() const override { return type_; }
	bool Load(const mjModel *model, mjData *data, std::string &error) override;
	void Control(const mjModel *, mjData *) override {}
	void Passive(const mjModel *, mjData *) override {}
	void Render(const mjModel *, mjData *, mjvScene *) override {}
	void LastStage(const mjModel *, mjData *) override {}
	void Reset() override {}
	void GeometryChanged(const mjModel *, mjData *, int) override {}
	PluginStat Statistics() const override;
	void *BackendObject() override { return nullptr; }

private:
	struct Published
	{
		ServerCamera camera;
		CameraStreamSink::Stream stream;
		rendering::PlaneMask open_planes = rendering::PlaneMask::kNone;
		std::unique_ptr<OffscreenCameraHandle> handle;
		std::array<std::uint64_t, 3> last_capture{};
		bool open_failed = false;
	};

	void Run();
	void Refresh(Published &published, std::size_t index);

	ServerContext &context_;
	SinkFactory make_sink_;
	std::chrono::milliseconds poll_period_;
	std::string name_ = "offscreen_cameras";
	std::string type_ = "mujoco_nexus_ros/OffscreenCameraPublisher";
	double load_time_ = -1.0;

	std::unique_ptr<CameraStreamSink> sink_;
	std::vector<Published> cameras_;

	std::mutex stop_mutex_;
	std::condition_variable stop_changed_;
	bool stop_ = false;
	std::thread worker_;
};

} // namespace mujoco_nexus::ros
