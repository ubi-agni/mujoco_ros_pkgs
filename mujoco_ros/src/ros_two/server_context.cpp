#include <mujoco_nexus/ros/ros_two/server_context.hpp>

#include <geometry_msgs/msg/transform_stamped.hpp>

#include <stdexcept>

namespace mujoco_nexus::ros::ros_two {

RosServerContext::RosServerContext(rclcpp::Node &node, rclcpp::Executor::SharedPtr executor,
                                   middleware::MiddlewareCore &core, SensorHub &sensors,
                                   rendering::OffscreenHost *offscreen)
    : ServerContext(node.get_name(), node.get_fully_qualified_name(), core, sensors, offscreen)
    , node_(node)
    , executor_(std::move(executor))
{
	if (!executor_) {
		throw std::invalid_argument("ROS 2 ServerContext requires an executor");
	}
}

void RosServerContext::AddNodeToExecutor(const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr &node)
{
	executor_->add_node(node);
}

void RosServerContext::RemoveNodeFromExecutor(const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr &node)
{
	executor_->remove_node(node);
}

void RosServerContext::PublishStaticTransforms(const std::vector<StaticTransform> &transforms,
                                               const StaticTransform & /*registered*/)
{
	if (!static_broadcaster_) {
		static_broadcaster_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(node_);
	}
	std::vector<geometry_msgs::msg::TransformStamped> messages;
	messages.reserve(transforms.size());
	const auto stamp = node_.get_clock()->now();
	for (const auto &transform : transforms) {
		geometry_msgs::msg::TransformStamped message;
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

} // namespace mujoco_nexus::ros::ros_two
