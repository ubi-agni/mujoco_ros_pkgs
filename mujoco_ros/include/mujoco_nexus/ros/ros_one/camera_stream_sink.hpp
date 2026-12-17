#pragma once

#include <mujoco_nexus/ros/offscreen_camera_publisher.hpp>
#include <mujoco_nexus/ros/ros_one/server_context.hpp>

#include <image_transport/image_transport.h>
#include <ros/ros.h>
#include <sensor_msgs/CameraInfo.h>

#include <array>
#include <memory>
#include <vector>

namespace mujoco_nexus::ros::ros_one {

/**
 * Publishes host-owned cameras under the server node handle with the established camera topic layout:
 * `<server>/<cam_config/<cam>/topic>/<name_rgb|name_depth|name_segment>/{image_raw,camera_info}` (camera_info latched),
 * frame `<cam>_optical_frame`, stamped with the capture's simulation time. Reads `cam_config/<cam>/{stream_type,
 * frequency,width,height,topic,name_rgb,name_depth,name_segment}`; missing width/height keep the caller's size
 * (normally offwidth x offheight).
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
		::ros::Publisher info;
	};
	struct Camera
	{
		std::unique_ptr<::ros::NodeHandle> node_handle;
		std::unique_ptr<image_transport::ImageTransport> transport;
		std::string optical_frame;
		rendering::PlaneMask planes = rendering::PlaneMask::kNone;
		sensor_msgs::CameraInfo info;
		std::array<Channel, 3> channels;
	};

	RosServerContext &context_;
	std::vector<Camera> cameras_;
};

} // namespace mujoco_nexus::ros::ros_one
