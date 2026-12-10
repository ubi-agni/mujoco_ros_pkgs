#include <mujoco_nexus/ros/ros_one/camera_stream_sink.hpp>

#include <mujoco_nexus/ros/common_types.hpp>
#include <mujoco_nexus/ros/logging.hpp>
#include <mujoco_nexus/ros/util.hpp>

#include <sensor_msgs/Image.h>
#include <sensor_msgs/image_encodings.h>

#include <cmath>
#include <cstring>

namespace mujoco_nexus::ros::ros_one {

namespace {

rendering::PlaneMask PlanesOf(int stream_type)
{
	return static_cast<rendering::PlaneMask>(static_cast<std::uint8_t>(stream_type)) & rendering::PlaneMask::kAll;
}

sensor_msgs::CameraInfo MakeCameraInfo(const ServerCamera &camera, const std::string &optical_frame)
{
	sensor_msgs::CameraInfo info;
	info.header.frame_id = optical_frame;
	info.width           = static_cast<decltype(info.width)>(camera.width);
	info.height          = static_cast<decltype(info.height)>(camera.height);
	const double fovy    = camera.fovy_deg * M_PI / 180.0;
	const double focal   = (1.0 / std::tan(fovy / 2.0)) * camera.height / 2.0;
	const double cx      = (camera.width - 1) / 2.0;
	const double cy      = (camera.height - 1) / 2.0;
	info.K               = { focal, 0.0, cx, 0.0, focal, cy, 0.0, 0.0, 1.0 };
	info.R               = { 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0 };
	info.P               = { focal, 0.0, cx, 0.0, 0.0, focal, cy, 0.0, 0.0, 0.0, 1.0, 0.0 };
	return info;
}

const char *EncodingOf(rendering::PlaneKind plane)
{
	return plane == rendering::PlaneKind::kDepth ? sensor_msgs::image_encodings::TYPE_32FC1.c_str() :
	                                               sensor_msgs::image_encodings::RGB8.c_str();
}

} // namespace

CameraStreamSink::CameraStreamSink(RosServerContext &context) : context_(context) {}

CameraStreamSink::Stream CameraStreamSink::Advertise(const ServerCamera &camera)
{
	auto &nh = context_.node_handle();
	std::string config_root;
	if (!nh.searchParam("cam_config", config_root)) {
		config_root = "cam_config";
	}
	const auto prefix    = config_root + "/" + camera.name + "/";
	const int stream_raw = nh.param<int>(prefix + "stream_type", static_cast<int>(rendering::kDEFAULT_CAM_STREAM_TYPE));
	const double hz      = nh.param<double>(prefix + "frequency", rendering::kDEFAULT_CAM_PUB_FREQ);
	if (nh.hasParam(prefix + "width") || nh.hasParam(prefix + "height")) {
		MJR_WARN_STREAM("cam_config/" << camera.name << "/width,height are ignored: host-owned cameras render at the "
		                              << "model's offwidth x offheight (" << camera.width << "x" << camera.height << ")");
	}
	const auto topic                       = nh.param<std::string>(prefix + "topic", "cameras/" + camera.name);
	const std::array<std::string, 3> names = {
		nh.param<std::string>(prefix + "name_rgb", rendering::kDEFAULT_CAM_RGB_TOPIC),
		nh.param<std::string>(prefix + "name_depth", rendering::kDEFAULT_CAM_DEPTH_TOPIC),
		nh.param<std::string>(prefix + "name_segment", rendering::kDEFAULT_CAM_SEGMENT_TOPIC),
	};

	Camera published;
	published.node_handle   = std::make_unique<::ros::NodeHandle>(nh, topic);
	published.transport     = std::make_unique<image_transport::ImageTransport>(*published.node_handle);
	published.optical_frame = camera.name + "_optical_frame";
	published.planes        = PlanesOf(stream_raw);
	published.info          = MakeCameraInfo(camera, published.optical_frame);
	for (const auto plane :
	     { rendering::PlaneKind::kRgb, rendering::PlaneKind::kDepth, rendering::PlaneKind::kSegmentation }) {
		if (!HasPlane(published.planes, plane)) {
			continue;
		}
		const auto &name = names[static_cast<std::size_t>(plane)];
		auto &target     = published.channels[static_cast<std::size_t>(plane)];
		target.image     = published.transport->advertise(name + "/image_raw", 1);
		target.info      = published.node_handle->advertise<sensor_msgs::CameraInfo>(name + "/camera_info", 1, true);
	}

	Stream stream;
	stream.planes = published.planes;
	if (hz > 0.0) {
		stream.cadence = std::chrono::nanoseconds(std::llround(1e9 / hz));
	} else {
		MJR_WARN_STREAM("cam_config/" << camera.name << "/frequency must be positive; camera is not published");
		stream.planes = rendering::PlaneMask::kNone;
	}
	cameras_.push_back(std::move(published));
	return stream;
}

rendering::PlaneMask CameraStreamSink::SubscribedPlanes(std::size_t index) const
{
	const auto &camera = cameras_.at(index);
	auto planes        = rendering::PlaneMask::kNone;
	for (const auto plane :
	     { rendering::PlaneKind::kRgb, rendering::PlaneKind::kDepth, rendering::PlaneKind::kSegmentation }) {
		if (!HasPlane(camera.planes, plane)) {
			continue;
		}
		const auto &channel = camera.channels[static_cast<std::size_t>(plane)];
		if (channel.image.getNumSubscribers() > 0 || channel.info.getNumSubscribers() > 0) {
			const auto bit = plane == rendering::PlaneKind::kRgb   ? rendering::PlaneMask::kRgb :
			                 plane == rendering::PlaneKind::kDepth ? rendering::PlaneMask::kDepth :
			                                                         rendering::PlaneMask::kSegmentation;
			planes         = planes | bit;
		}
	}
	return planes;
}

void CameraStreamSink::Publish(std::size_t index, rendering::PlaneKind plane, const rendering::FrameLease &lease)
{
	auto &camera           = cameras_.at(index);
	auto &channel          = camera.channels[static_cast<std::size_t>(plane)];
	const auto stamp       = util::toRosTime(lease.simulation_time_ns());
	const auto &layout     = lease.layout();
	auto image             = boost::make_shared<sensor_msgs::Image>();
	image->header.stamp    = stamp;
	image->header.frame_id = camera.optical_frame;
	image->width           = static_cast<decltype(image->width)>(layout.width);
	image->height          = static_cast<decltype(image->height)>(layout.height);
	image->encoding        = EncodingOf(plane);
	image->step            = static_cast<decltype(image->step)>(layout.stride_bytes);
	image->data.resize(lease.bytes().size());
	std::memcpy(image->data.data(), lease.bytes().data(), lease.bytes().size());
	channel.image.publish(image);

	auto info         = camera.info;
	info.header.stamp = stamp;
	channel.info.publish(info);
}

} // namespace mujoco_nexus::ros::ros_one
