#include <gtest/gtest.h>

#include <mujoco_nexus/ros/package_resolver.hpp>

#include <filesystem>
#include <stdexcept>

// The ROS flavors' PackageResolver: the one place package:// is resolved (mujoco_nexus itself has none).
namespace {

TEST(RosPackageResolver, ResolvesAPackageOnTheIndex)
{
	const auto resolver = mujoco_nexus::ros::MakeRosPackageResolver();
	// mujoco_ros is a catkin/ament package in every build layout; the plain-CMake core is on the index only when the
	// environment adds its prefix (an ament underlay does, a colcon build of ROS 1 does not).
	const std::string share = resolver("mujoco_ros");
	EXPECT_TRUE(std::filesystem::exists(std::filesystem::path(share) / "package.xml"))
	    << "the resolver must return the share directory of a package on the index, share: " << share;
}

TEST(RosPackageResolver, UnknownPackageThrows)
{
	const auto resolver = mujoco_nexus::ros::MakeRosPackageResolver();
	EXPECT_THROW(resolver("no_such_package_for_mujoco_ros"), std::runtime_error);
}

} // namespace
