#pragma once

#include <mujoco_nexus/ros/ros_version.hpp>
#include <mujoco_nexus/runtime_options.hpp>
#include <mujoco_nexus/ros/sensor_hub.hpp>
#include <mujoco_nexus/studio/control_api_service.hpp>
#include <mujoco_nexus/studio/studio_server.hpp>

#if MJR_ROS_VERSION == ROS_1
#include <ros/node_handle.h>
#else
#include <rclcpp/executor.hpp>
#include <rclcpp/node.hpp>
#endif

#include <functional>
#include <memory>
#include <optional>
#include <string>

namespace mujoco_nexus::ros::studio {

/// Runs the ROS Simulation Server inside a larger process (see StudioServerOptions). Studio then leaves
/// SIGINT/SIGTERM to that process, which stops the server through quit_requested.
struct RosStudioEmbedding
{
	std::function<bool()> quit_requested;
	/// The SensorHub of the server's plugins; valid as long as the handle.
	std::function<void(mujoco_nexus::studio::StudioServerHandle &, SensorHub &)> on_ready;
	/// Called just before on_ready with the server's one ControlApiGate, which the embedder may keep: a call
	/// through it after the host quit is refused, and Close() has drained the calls running before on_quitting.
	std::function<void(const std::shared_ptr<mujoco_nexus::studio::ControlApiGate> &)> on_control_api;
	std::function<void()> on_quitting;
	std::optional<RuntimeOptionsPatch> runtime_options;
};

/**
 * The ROS flavor Simulation Server: reads the server parameters, attaches the ROS parameter and /clock ports and
 * runs the configured MuJoCo ROS plugins (plus, with render_offscreen, the offscreen camera publisher) on a Studio
 * host. Blocks until Studio quits and returns RunStudioServer's result.
 *
 * Throws std::runtime_error for parameters the Studio host cannot honor, so configured robot behavior is never
 * silently dropped. `embedding` null runs a standalone server that quits on SIGINT/SIGTERM.
 */
#if MJR_ROS_VERSION == ROS_1
/// `nh` is the server's private node handle and must be spun by the caller.
int RunRosStudioServer(::ros::NodeHandle &nh, const std::string &admin_hash,
                       const RosStudioEmbedding *embedding = nullptr);
#else
/// `node` holds the server parameters (declared from overrides) and must be spun by `executor`; plugins add their
/// own nodes to `executor`.
int RunRosStudioServer(const rclcpp::Node::SharedPtr &node, const std::shared_ptr<rclcpp::Executor> &executor,
                       const std::string &admin_hash, const RosStudioEmbedding *embedding = nullptr);
#endif

} // namespace mujoco_nexus::ros::studio
