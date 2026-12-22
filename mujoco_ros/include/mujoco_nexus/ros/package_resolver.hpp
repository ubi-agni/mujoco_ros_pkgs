#pragma once

#include <mujoco_nexus/package_resolver.hpp>

namespace mujoco_nexus::ros {

/// The PackageResolver of this ROS flavor: ament_index_cpp on ROS 2, ros::package::getPath on ROS 1. Throws
/// std::runtime_error from the resolver when the package is not on the index.
PackageResolver MakeRosPackageResolver();

} // namespace mujoco_nexus::ros
