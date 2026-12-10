#include <mujoco_nexus/ros/ros_two/camera_stream_sink.hpp>

#include <mujoco_nexus/ros/common_types.hpp>
#include <mujoco_nexus/ros/logging.hpp>
#include <mujoco_nexus/ros/util.hpp>

#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <cmath>
#include <cstring>

namespace mujoco_nexus::ros::ros_two {

namespace {

template <typename T>
T ParamOr(const rclcpp::Node &node, const std::string &name, T fallback)
{
	return node.has_parameter(name) ? node.get_parameter(name).get_value<T>() : fallback;
}

double FrequencyParam(const rclcpp::Node &node, const std::string &name)
{
	if (!node.has_parameter(name)) {
		return rendering::kDEFAULT_CAM_PUB_FREQ;
	}
	const auto parameter = node.get_parameter(name);
	return parameter.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER ? static_cast<double>(parameter.as_int()) :
	                                                                          parameter.as_double();
}

rendering::PlaneMask PlanesOf(int stream_type)
{
	return static_cast<rendering::PlaneMask>(static_cast<std::uint8_t>(stream_type)) & rendering::PlaneMask::kAll;
}

sensor_msgs::msg::CameraInfo MakeCameraInfo(const ServerCamera &camera, const std::string &optical_frame)
{
	sensor_msgs::msg::CameraInfo info;
	info.header.frame_id = optical_frame;
	info.width           = static_cast<decltype(info.width)>(camera.width);
	info.height          = static_cast<decltype(info.height)>(camera.height);
	const double fovy    = camera.fovy_deg * M_PI / 180.0;
	const double focal   = (1.0 / std::tan(fovy / 2.0)) * camera.height / 2.0;
	const double cx      = (camera.width - 1) / 2.0;
	const double cy      = (camera.height - 1) / 2.0;
	info.k               = { focal, 0.0, cx, 0.0, focal, cy, 0.0, 0.0, 1.0 };
	info.r               = { 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0 };
	info.p               = { focal, 0.0, cx, 0.0, 0.0, focal, cy, 0.0, 0.0, 0.0, 1.0, 0.0 };
	return info;
}

const char *EncodingOf(rendering::PlaneKind plane)
{
	return plane == rendering::PlaneKind::kDepth ? sensor_msgs::image_encodings::TYPE_32FC1 :
	                                               sensor_msgs::image_encodings::RGB8;
}

} // namespace

CameraStreamSink::CameraStreamSink(RosServerContext &context) : context_(context) {}

CameraStreamSink::Stream CameraStreamSink::Advertise(const ServerCamera &camera)
{
	auto &node           = context_.node();
	const auto prefix    = "cam_config." + camera.name + ".";
	const int stream_raw = ParamOr<int>(node, prefix + "stream_type", rendering::kDEFAULT_CAM_STREAM_TYPE);
	const double hz      = FrequencyParam(node, prefix + "frequency");
	if (node.has_parameter(prefix + "width") || node.has_parameter(prefix + "height")) {
		MJR_WARN_STREAM("cam_config." << camera.name << ".width/height are ignored: host-owned cameras render at the "
		                              << "model's offwidth x offheight (" << camera.width << "x" << camera.height << ")");
	}
	const std::string topic = ParamOr<std::string>(node, prefix + "topic", "cameras/" + camera.name);
	const std::string base  = !topic.empty() && topic.front() == '/' ? topic : context_.server_namespace() + "/" + topic;
	const std::array<std::string, 3> names = {
		ParamOr<std::string>(node, prefix + "name_rgb", rendering::kDEFAULT_CAM_RGB_TOPIC),
		ParamOr<std::string>(node, prefix + "name_depth", rendering::kDEFAULT_CAM_DEPTH_TOPIC),
		ParamOr<std::string>(node, prefix + "name_segment", rendering::kDEFAULT_CAM_SEGMENT_TOPIC),
	};

	Camera published;
	published.optical_frame = camera.name + "_optical_frame";
	published.planes        = PlanesOf(stream_raw);
	published.info          = MakeCameraInfo(camera, published.optical_frame);
	auto image_qos          = rmw_qos_profile_default;
	image_qos.depth         = 1;
	for (const auto plane :
	     { rendering::PlaneKind::kRgb, rendering::PlaneKind::kDepth, rendering::PlaneKind::kSegmentation }) {
		if (!HasPlane(published.planes, plane)) {
			continue;
		}
		const auto channel = base + "/" + names[static_cast<std::size_t>(plane)];
		auto &target       = published.channels[static_cast<std::size_t>(plane)];
		target.image       = image_transport::create_publisher(&node, channel + "/image_raw", image_qos);
		target.info        = node.create_publisher<sensor_msgs::msg::CameraInfo>(channel + "/camera_info", 1);
	}

	Stream stream;
	stream.planes = published.planes;
	if (hz > 0.0) {
		stream.cadence = std::chrono::nanoseconds(std::llround(1e9 / hz));
	} else {
		MJR_WARN_STREAM("cam_config." << camera.name << ".frequency must be positive; camera is not published");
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
		if (channel.image.getNumSubscribers() > 0 || channel.info->get_subscription_count() > 0) {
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
	auto image             = std::make_unique<sensor_msgs::msg::Image>();
	image->header.stamp    = stamp;
	image->header.frame_id = camera.optical_frame;
	image->width           = static_cast<decltype(image->width)>(layout.width);
	image->height          = static_cast<decltype(image->height)>(layout.height);
	image->encoding        = EncodingOf(plane);
	image->step            = static_cast<decltype(image->step)>(layout.stride_bytes);
	image->data.resize(lease.bytes().size());
	std::memcpy(image->data.data(), lease.bytes().data(), lease.bytes().size());
	channel.image.publish(std::move(image));

	auto info         = camera.info;
	info.header.stamp = stamp;
	channel.info->publish(info);
}

} // namespace mujoco_nexus::ros::ros_two
