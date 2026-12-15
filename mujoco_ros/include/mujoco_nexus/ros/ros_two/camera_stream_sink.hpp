#pragma once

#include <mujoco_nexus/ros/offscreen_camera_publisher.hpp>
#include <mujoco_nexus/ros/ros_two/server_context.hpp>

#include <image_transport/image_transport.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>

#include <array>
#include <vector>

namespace mujoco_nexus::ros::ros_two {

/**
 * Publishes host-owned cameras on the server node with the established camera topic layout:
 * `<server>/<cam_config.<cam>.topic>/<name_rgb|name_depth|name_segment>/{image_raw,camera_info}`, frame
 * `<cam>_optical_frame`, stamped with the capture's simulation time. Reads `cam_config.<cam>.{stream_type,frequency,
 * width,height,topic,name_rgb,name_depth,name_segment}`; missing width/height keep the caller's size (normally
 * offwidth x offheight).
 */
class CameraStreamSink final : public mujoco_nexus::ros::CameraStreamSink
{
public:
	explicit CameraStreamSink(RosServerContext &context);

	Stream Advertise(ServerCamera &camera) override;
	rendering::PlaneMask SubscribedPlanes(std::size_t index) const override;
	void Publish(std::size_t index, rendering::PlaneKind plane, const rendering::FrameLease &lease) override;

private:
	struct Channel
	{
		image_transport::Publisher image;
		rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr info;
	};
	struct Camera
	{
		std::string optical_frame;
		rendering::PlaneMask planes = rendering::PlaneMask::kNone;
		sensor_msgs::msg::CameraInfo info;
		std::array<Channel, 3> channels;
	};

	RosServerContext &context_;
	std::vector<Camera> cameras_;
};

} // namespace mujoco_nexus::ros::ros_two
