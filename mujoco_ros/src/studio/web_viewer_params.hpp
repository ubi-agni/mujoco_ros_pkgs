#pragma once

// Not installed: the web viewer parameter readers, visible to the server and its tests.

#include <mujoco_nexus/ros/ros_version.hpp>
#include <mujoco_nexus/studio/studio_server.hpp>
#include <mujoco_nexus/studio/web/web_viewer_listener.hpp>

#include <string>

#if MJR_ROS_VERSION == ROS_1
#include <ros/node_handle.h>
#else
#include <rclcpp/node.hpp>
#endif

namespace mujoco_nexus::ros::studio {

#if MJR_ROS_VERSION == ROS_1
/// Reads `web_viewer/{enable,bind_address,port,dist_dir,assets_dir}`; an absent key keeps the WebViewerOptions
/// default. Throws std::runtime_error for a key of the wrong type or a port outside [0, 65535].
mujoco_nexus::studio::web::WebViewerOptions ReadWebViewerOptions(const ::ros::NodeHandle &nh);
/// Reads `web_viewer/allow_active` (default true): whether a browser UI may hold the Active role. Throws
/// std::runtime_error for a value that is not a bool.
bool ReadAllowWebActive(const ::ros::NodeHandle &nh);
#else
/// Reads `web_viewer.{enable,bind_address,port,dist_dir,assets_dir}`; an absent key keeps the WebViewerOptions
/// default. Throws for a key of the wrong type (rclcpp::exceptions::InvalidParameterTypeException) or a port outside
/// [0, 65535] (std::runtime_error).
mujoco_nexus::studio::web::WebViewerOptions ReadWebViewerOptions(const rclcpp::Node &node);
/// Reads `web_viewer.allow_active` (default true): whether a browser UI may hold the Active role. Throws
/// rclcpp::exceptions::InvalidParameterTypeException for a value that is not a bool.
bool ReadAllowWebActive(const rclcpp::Node &node);
#endif

/// The StudioServerOptions the server starts with: the production composition of its parameter reader and the
/// parameter-to-options mapping, exposed so tests can pin the whole path (e.g. `web_viewer.allow_active`).
#if MJR_ROS_VERSION == ROS_1
mujoco_nexus::studio::StudioServerOptions ReadStudioServerOptions(const ::ros::NodeHandle &nh,
                                                                  const std::string &admin_hash);
#else
mujoco_nexus::studio::StudioServerOptions ReadStudioServerOptions(const rclcpp::Node &node,
                                                                  const std::string &admin_hash);
#endif

/// The address to open in a browser for a listener bound to `bind_address:port`. IPv6 hosts are bracketed. A wildcard
/// bind (`0.0.0.0`, `::`) cannot be opened, so it is replaced by this machine's hostname. Throws std::runtime_error
/// if the hostname cannot be read.
std::string WebViewerUrl(const std::string &bind_address, int port);

} // namespace mujoco_nexus::ros::studio
