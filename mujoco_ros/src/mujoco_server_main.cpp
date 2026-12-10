// ROS flavor Simulation Server executable (mujoco_nexus::ros::studio::RunRosStudioServer): Studio owns model, data and
// stepping and quits on SIGINT/SIGTERM.

#include <mujoco/mujoco.h>
#include <mujoco_nexus/ros/logging.hpp>
#include <mujoco_nexus/ros/ros_version.hpp>
#include <mujoco_nexus/ros/studio/ros_studio_server.hpp>
#include <mujoco_nexus/ros/version.hpp>

#if MJR_ROS_VERSION == ROS_1
#include <ros/ros.h>
#else
#include <rclcpp/rclcpp.hpp>
#endif

#include <cstdio>
#include <exception>
#include <memory>
#include <string>
#include <string_view>
#include <thread>

namespace {

constexpr char kNodeName[] = "mujoco_server";

std::string AdminHashArg(int argc, char **argv)
{
	for (int i = 1; i + 1 < argc; ++i) {
		// An empty hash leaves no value token; the next one is then another flag such as --ros-args.
		if (std::string_view(argv[i]) == "--admin-hash" && std::string_view(argv[i + 1]).rfind("--", 0) != 0) {
			return argv[i + 1];
		}
	}
	return {};
}

#if MJR_ROS_VERSION == ROS_1

int RunServer(int argc, char **argv)
{
	::ros::init(argc, argv, kNodeName, ::ros::init_options::NoSigintHandler);
	::ros::NodeHandle nh("~");
	::ros::AsyncSpinner spinner(1);
	spinner.start();

	int rc = 1;
	try {
		rc = mujoco_nexus::ros::studio::RunRosStudioServer(nh, AdminHashArg(argc, argv));
	} catch (const std::exception &e) {
		MJR_ERROR("MuJoCo ROS server failed: %s", e.what());
	}

	spinner.stop();
	::ros::shutdown();
	return rc;
}

#else // MJR_ROS_VERSION == ROS_2

int RunServer(int argc, char **argv)
{
	// Studio's window owns SIGINT/SIGTERM and quits cleanly on them; rclcpp is shut down afterwards.
	rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
	auto node = std::make_shared<rclcpp::Node>(
	    kNodeName, rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
	// Shared, as plugins add their own nodes to it through the ServerContext.
	auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
	executor->add_node(node);
	std::thread spin_thread([&executor] { executor->spin(); });

	int rc = 1;
	try {
		rc = mujoco_nexus::ros::studio::RunRosStudioServer(node, executor, AdminHashArg(argc, argv));
	} catch (const std::exception &e) {
		MJR_ERROR("MuJoCo ROS server failed: %s", e.what());
	}

	// Unlike executor.cancel(), a context shutdown also stops a spin() that has not started yet.
	rclcpp::shutdown();
	spin_thread.join();
	return rc;
}

#endif

} // namespace

int main(int argc, char **argv)
{
	if (mjVERSION_HEADER != mj_version()) {
		std::fprintf(stderr, "[mujoco_server] MuJoCo headers (%ld) and library (%s) differ\n",
		             static_cast<long>(mjVERSION_HEADER), mj_versionString());
		return 1;
	}
	MJR_INFO_STREAM("MuJoCo ROS " << MJR_PROJECT_VERSION << " (" << MJR_GIT_DESCRIBE << (MJR_GIT_DIRTY ? ", dirty" : "")
	                              << ") with MuJoCo " << mj_versionString());
	return RunServer(argc, argv);
}
