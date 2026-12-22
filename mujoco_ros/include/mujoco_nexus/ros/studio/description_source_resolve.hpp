#pragma once

#include <mujoco_nexus/description_bundle.hpp>

#include <string>

namespace mujoco_nexus::ros::studio {

/**
 * Reads the description text a bundle source names. A file source reads its path; a topic source subscribes to a
 * std_msgs/String topic for up to 5 s and takes the first message, so the publisher must latch it (ROS 2:
 * transient_local + reliable; ROS 1: latch=true). Needs an initialized ROS context for topic sources. Throws
 * std::runtime_error when the file cannot be read or no message arrives in time; nothing falls back.
 */
std::string ResolveDescriptionSourceToText(const DescriptionSource &source);

} // namespace mujoco_nexus::ros::studio
