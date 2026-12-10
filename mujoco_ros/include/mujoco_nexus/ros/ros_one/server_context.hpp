#pragma once

#include <mujoco_nexus/ros/server_context.hpp>

#include <ros/node_handle.h>
#include <tf2_ros/static_transform_broadcaster.h>

#include <memory>
#include <vector>

namespace mujoco_nexus::ros::ros_one {

/// ROS 1 ServerContext: the server's private node handle, under which plugins read parameters and advertise.
class RosServerContext : public ServerContext
{
public:
	/// `node_handle` must outlive the context. Its namespace is the server namespace, its last segment the name.
	RosServerContext(::ros::NodeHandle &node_handle, middleware::MiddlewareCore &core, SensorHub &sensors,
	                 rendering::OffscreenHost *offscreen);

	::ros::NodeHandle &node_handle() const { return node_handle_; }

protected:
	/// Sends the full set on /tf_static through one latched broadcaster created on first use. roscpp shares one
	/// latched publication per topic and process, so a second broadcaster would replace this set for late joiners.
	void PublishStaticTransforms(const std::vector<StaticTransform> &transforms,
	                             const StaticTransform &registered) override;

private:
	::ros::NodeHandle &node_handle_;
	std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_broadcaster_;
};

} // namespace mujoco_nexus::ros::ros_one
