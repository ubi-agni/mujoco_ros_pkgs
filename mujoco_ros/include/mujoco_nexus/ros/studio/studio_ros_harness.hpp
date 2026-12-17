#pragma once

#include <mujoco_nexus/ros/ros_version.hpp>

#if MJR_ROS_VERSION == ROS_2

#include <mujoco_nexus/ros/sensor_hub.hpp>
#include <mujoco_nexus/studio/studio_server.hpp>

#include <rclcpp/parameter_value.hpp>

#include <atomic>
#include <chrono>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace mujoco_nexus::ros::studio::testing {

struct StudioRosHarnessOptions
{
	/// Model the server loads at start.
	std::string modelfile;
	/// Applied as the `unpause` parameter (start_paused=true is unpause=false). Wins over `param_overrides`.
	bool start_paused     = true;
	bool headless         = true;
	std::string node_name = "mujoco_server";
	/// Empty outside eval mode.
	std::string admin_hash;
	/// How long Start waits for the server to become ready before it fails.
	std::chrono::milliseconds start_timeout{ 30000 };
	/// How long Shutdown waits for the server thread to end after quit before it is abandoned and Shutdown throws.
	std::chrono::milliseconds stop_timeout{ 10000 };
	/// Test seam for the stop-failure path: while it holds false the server ignores quit, so Shutdown cannot end it.
	/// Set it to true afterwards to let the abandoned (leaked) server thread end. Null in normal use.
	std::shared_ptr<std::atomic<bool>> quit_gate;
	/// Test seam for the start-timeout path: while it holds false, Start treats the server as not ready even after
	/// plugins bind. Null in normal use. Needed because a 1 ms timeout races a fast pendulum load on CI.
	std::shared_ptr<std::atomic<bool>> ready_gate;
	/// Extra node parameter overrides (plugins, cameras, ...), applied before the fields above.
	std::vector<std::pair<std::string, rclcpp::ParameterValue>> param_overrides;
};

/// Runs the ROS Simulation Server (RunRosStudioServer) inside the test process so a gtest can drive it through a
/// separate client node, and borrow model and data only through handle(). The server node and its executor run on
/// harness-owned threads; the client node is the caller's.
class StudioRosHarness
{
public:
	StudioRosHarness();
	~StudioRosHarness();
	StudioRosHarness(const StudioRosHarness &)            = delete;
	StudioRosHarness &operator=(const StudioRosHarness &) = delete;

	/// Blocks until the Studio app is ready and the first plugin rebind has completed: plugin_generation() > 0 and the
	/// Plugin Host has an active generation (a model with zero plugins still qualifies). On return SensorHub and
	/// ReadyPluginCount() are safe to read; `ready()` means the same. Throws std::runtime_error when the server ends
	/// first (failed load, unsupported parameter) or is not ready in time; the harness is then not ready and holds no
	/// thread.
	void Start(StudioRosHarnessOptions options);
	/// Quits the server and joins its threads. A no-op when not running. Fail-loud policy: when the server thread does
	/// not end within `stop_timeout` it is abandoned (leaked together with its state), the harness is reset to a fresh
	/// not-ready state, and std::runtime_error is thrown. The destructor cannot throw, so it prints to stderr and calls
	/// std::abort() in that case rather than let a zombie server thread corrupt the next test in the process.
	void Shutdown();
	bool ready() const;
	/// Valid after Start until Shutdown; use handle().core() for the Middleware Core.
	mujoco_nexus::studio::StudioServerHandle &handle();
	/// The SensorHub of the server's plugins, same lifetime as handle().
	SensorHub &sensors();
	/// Fully qualified server node name; clients prefix services, actions and topics with it.
	std::string server_namespace() const;

private:
	struct Impl;
	std::unique_ptr<Impl> impl_;
};

} // namespace mujoco_nexus::ros::studio::testing

#endif
