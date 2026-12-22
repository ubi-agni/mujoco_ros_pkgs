#include <mujoco_nexus/ros/ros_one/server_context.hpp>

#include <geometry_msgs/TransformStamped.h>
#include <ros/time.h>

namespace mujoco_nexus::ros::ros_one {

namespace {

std::string LastSegment(const std::string &path)
{
	const auto slash = path.find_last_of('/');
	return slash == std::string::npos ? path : path.substr(slash + 1);
}

} // namespace

RosServerContext::RosServerContext(::ros::NodeHandle &node_handle, middleware::MiddlewareCore &core, SensorHub &sensors,
                                   rendering::OffscreenHost *offscreen)
    : ServerContext(LastSegment(node_handle.getNamespace()), node_handle.getNamespace(), core, sensors, offscreen)
    , node_handle_(node_handle)
{
}

void RosServerContext::PublishStaticTransforms(const std::vector<StaticTransform> &transforms,
                                               const StaticTransform & /*registered*/)
{
	if (!static_broadcaster_) {
		static_broadcaster_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>();
	}
	std::vector<geometry_msgs::TransformStamped> messages;
	messages.reserve(transforms.size());
	const auto stamp = ::ros::Time::now();
	for (const auto &transform : transforms) {
		geometry_msgs::TransformStamped message;
		message.header.stamp            = stamp;
		message.header.frame_id         = transform.parent_frame;
		message.child_frame_id          = transform.child_frame;
		message.transform.translation.x = transform.position[0];
		message.transform.translation.y = transform.position[1];
		message.transform.translation.z = transform.position[2];
		message.transform.rotation.w    = transform.orientation[0];
		message.transform.rotation.x    = transform.orientation[1];
		message.transform.rotation.y    = transform.orientation[2];
		message.transform.rotation.z    = transform.orientation[3];
		messages.push_back(std::move(message));
	}
	static_broadcaster_->sendTransform(messages);
}

} // namespace mujoco_nexus::ros::ros_one
