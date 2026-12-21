#include <gtest/gtest.h>

#include <mujoco_nexus/ros/package_resolver.hpp>

#include <filesystem>
#include <stdexcept>

// The ROS flavors' PackageResolver: the one place package:// is resolved (mujoco_nexus itself has none).
namespace {

TEST(RosPackageResolver, ResolvesAPackageOnTheIndex)
{
	const auto resolver     = mujoco_nexus::ros::MakeRosPackageResolver();
	const std::string share = resolver("mujoco_nexus");
	EXPECT_TRUE(std::filesystem::exists(std::filesystem::path(share) / "assets" / "default_world.xml"))
	    << "mujoco_nexus must be discoverable by the package index, share: " << share;
}

TEST(RosPackageResolver, UnknownPackageThrows)
{
	const auto resolver = mujoco_nexus::ros::MakeRosPackageResolver();
	EXPECT_THROW(resolver("no_such_package_for_mujoco_ros"), std::runtime_error);
}

} // namespace
