#pragma once

#include <mujoco_nexus/ros/server_context.hpp>

#include <rclcpp/executor.hpp>
#include <rclcpp/node.hpp>
#include <tf2_ros/static_transform_broadcaster.h>

#include <memory>
#include <mutex>
#include <vector>

namespace mujoco_nexus::ros::ros_two {

/// ROS 2 ServerContext: the server node (parameters, publishers) and the executor plugin nodes join.
class RosServerContext : public ServerContext
{
public:
	/// `node` and `executor` must outlive the context. The name is the node name, the namespace its fully qualified
	/// name, under which plugin nodes are created.
	RosServerContext(rclcpp::Node &node, rclcpp::Executor::SharedPtr executor, middleware::MiddlewareCore &core,
	                 SensorHub &sensors, rendering::OffscreenHost *offscreen);

	rclcpp::Node &node() const { return node_; }
	const rclcpp::Executor::SharedPtr &executor() const { return executor_; }
	void AddNodeToExecutor(const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr &node);
	void RemoveNodeFromExecutor(const rclcpp::node_interfaces::NodeBaseInterface::SharedPtr &node);

protected:
	/// Sends the full set on /tf_static through one broadcaster created on first use.
	void PublishStaticTransforms(const std::vector<StaticTransform> &transforms,
	                             const StaticTransform &registered) override;

private:
	rclcpp::Node &node_;
	rclcpp::Executor::SharedPtr executor_;
	std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_broadcaster_;
};

} // namespace mujoco_nexus::ros::ros_two
