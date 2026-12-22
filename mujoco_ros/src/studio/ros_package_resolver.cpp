#include <mujoco_nexus/ros/package_resolver.hpp>
#include <mujoco_nexus/ros/ros_version.hpp>

#include <stdexcept>

#if MJR_ROS_VERSION == ROS_1
#include <ros/package.h>
#else
#include <ament_index_cpp/get_package_share_directory.hpp>
#endif

namespace mujoco_nexus::ros {

PackageResolver MakeRosPackageResolver()
{
	return [](const std::string &package_name) -> std::string {
#if MJR_ROS_VERSION == ROS_1
		std::string share = ::ros::package::getPath(package_name);
		if (share.empty()) {
			throw std::runtime_error("package '" + package_name + "' is not on ROS_PACKAGE_PATH");
		}
		return share;
#else
		try {
			return ament_index_cpp::get_package_share_directory(package_name);
		} catch (const std::exception &e) {
			// PackageNotFoundError is not a std::runtime_error; the PackageResolver contract is.
			throw std::runtime_error(e.what());
		}
#endif
	};
}

} // namespace mujoco_nexus::ros
