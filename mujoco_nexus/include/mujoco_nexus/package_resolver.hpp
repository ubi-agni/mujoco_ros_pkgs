#pragma once

#include <functional>
#include <string>

namespace mujoco_nexus {

/// Maps a package name to its share directory, for `package://<name>/<path>` URIs. Throws std::runtime_error when the
/// package is unknown. Only the ROS flavors provide one (ROS 1 and ROS 2 each look packages up their own way); a host
/// without one refuses `package://` URIs and still loads relative, absolute and `file://` paths.
using PackageResolver = std::function<std::string(const std::string &package_name)>;

} // namespace mujoco_nexus
