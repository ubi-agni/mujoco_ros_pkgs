#include <mujoco_ros/middleware/middleware_core.hpp>
#include <mujoco_ros/ros_version.hpp>
#include <mujoco_ros/studio/studio_ros_harness.hpp>
#include <mujoco_ros_msgs/srv/get_sim_info.hpp>
#include <mujoco_ros_msgs/srv/set_pause.hpp>
#include <mujoco_ros_testing_utils/ros_client_test_helpers.hpp>
#include <mujoco_ros_testing_utils/spinning_client_node.hpp>

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <memory>
#include <thread>

#if MJR_ROS_VERSION == ROS_2

using mujoco_ros::studio::testing::StudioRosHarness;
using mujoco_ros::studio::testing::StudioRosHarnessOptions;
using namespace std::chrono_literals;

namespace {

bool WaitUntil(const std::function<bool()> &condition, std::chrono::seconds timeout)
{
	const auto deadline = std::chrono::steady_clock::now() + timeout;
	while (!condition() && std::chrono::steady_clock::now() < deadline) {
		std::this_thread::sleep_for(10ms);
	}
	return condition();
}

StudioRosHarnessOptions PendulumOptions()
{
	StudioRosHarnessOptions options;
	options.modelfile = TEST_MODEL_FILE;
	return options;
}

class StudioRosHarnessTest : public ::testing::Test
{
protected:
	void SetUp() override { ASSERT_EQ(setenv("HOME", TEST_STUDIO_HOME, 1), 0); }
	StudioRosHarness harness_;
};

} // namespace

TEST_F(StudioRosHarnessTest, HarnessStartsPausedAndAdvertisesSetPause)
{
	harness_.Start(PendulumOptions());
	ASSERT_TRUE(harness_.ready());

	testing::SpinningClientNode client("harness_test_client");
	const std::string service = harness_.server_namespace() + "/set_pause";
	EXPECT_TRUE(WaitUntil([&] { return testing::service_exists_for_test(client.get(), service); }, 10s))
	    << service << " is not advertised";

	testing::ServiceCall<mujoco_ros_msgs::srv::GetSimInfo> info;
	ASSERT_TRUE(testing::service_call_for_test(client.get(), harness_.server_namespace() + "/get_sim_info", info));
	EXPECT_TRUE(info.response.state.paused);
}

TEST_F(StudioRosHarnessTest, HarnessClientCallsSetPauseOnServerNamespace)
{
	harness_.Start(PendulumOptions());
	testing::SpinningClientNode client("harness_test_client");

	testing::ServiceCall<mujoco_ros_msgs::srv::SetPause> pause;
	pause.request.paused = false;
	ASSERT_TRUE(testing::service_call_for_test(client.get(), harness_.server_namespace() + "/set_pause", pause));
	EXPECT_TRUE(pause.response.success);

	testing::ServiceCall<mujoco_ros_msgs::srv::GetSimInfo> info;
	ASSERT_TRUE(testing::service_call_for_test(client.get(), harness_.server_namespace() + "/get_sim_info", info));
	EXPECT_FALSE(info.response.state.paused);
}

TEST_F(StudioRosHarnessTest, HarnessStartPausedWinsOverUnpauseOverride)
{
	auto options         = PendulumOptions();
	options.start_paused = true;
	options.param_overrides.emplace_back("unpause", rclcpp::ParameterValue(true));
	harness_.Start(options);
	testing::SpinningClientNode client("harness_test_client");

	testing::ServiceCall<mujoco_ros_msgs::srv::GetSimInfo> info;
	ASSERT_TRUE(testing::service_call_for_test(client.get(), harness_.server_namespace() + "/get_sim_info", info));
	EXPECT_TRUE(info.response.state.paused);
}

// The server only polls quit once ready, so a timeout while it still loads must end through that poll and fail
// loud instead of hanging; the harness stays usable afterwards.
TEST_F(StudioRosHarnessTest, HarnessStartTimeoutFailsLoudAndAllowsRestart)
{
	auto options          = PendulumOptions();
	options.start_timeout = 1ms;
	EXPECT_THROW(harness_.Start(options), std::runtime_error);
	EXPECT_FALSE(harness_.ready());

	harness_.Start(PendulumOptions());
	EXPECT_TRUE(harness_.ready());
}

// A server thread that ignores quit must not be handed to the next Start: Shutdown fails loud and the harness starts
// over with fresh state.
TEST_F(StudioRosHarnessTest, HarnessShutdownFailsLoudWhenServerIgnoresQuitAndAllowsRestart)
{
	auto gate            = std::make_shared<std::atomic<bool>>(false);
	auto options         = PendulumOptions();
	options.stop_timeout = 300ms;
	options.quit_gate    = gate;
	harness_.Start(options);
	ASSERT_TRUE(harness_.ready());

	EXPECT_THROW(harness_.Shutdown(), std::runtime_error);
	EXPECT_FALSE(harness_.ready());
	// Let the abandoned server thread end on its own (its state is leaked, so it can). Studio allows one adapter at a
	// time, so a fresh Start is refused until the zombie has released it; that is the corruption Shutdown prevents
	// from reaching an unrelated test, so retry only that refusal and only for a bounded time.
	gate->store(true);

	const auto deadline = std::chrono::steady_clock::now() + 20s;
	bool started        = false;
	while (!started) {
		try {
			harness_.Start(PendulumOptions());
			started = true;
		} catch (const std::runtime_error &e) {
			ASSERT_NE(std::string(e.what()).find("only one adapter"), std::string::npos) << e.what();
			ASSERT_LT(std::chrono::steady_clock::now(), deadline) << "the abandoned server never released the adapter";
			std::this_thread::sleep_for(100ms);
		}
	}
	EXPECT_TRUE(harness_.ready());
}

TEST_F(StudioRosHarnessTest, HarnessFailedLoadNeverReportsReady)
{
	StudioRosHarnessOptions options;
	options.modelfile = "/nonexistent/no_such_model.xml";
	EXPECT_THROW(harness_.Start(options), std::runtime_error);
	EXPECT_FALSE(harness_.ready());
}

TEST_F(StudioRosHarnessTest, StartReturnsOnlyAfterFirstPluginRebind)
{
	// Zero plugins still bump the generation, so Start must not return before the first rebind either way.
	harness_.Start(PendulumOptions());
	EXPECT_GT(harness_.handle().core().plugin_generation().value(), 0u);
}

TEST_F(StudioRosHarnessTest, HarnessPluginParamOverrideLoadsPlugin)
{
	auto options = PendulumOptions();
	options.param_overrides.emplace_back("MujocoPlugins.names",
	                                     rclcpp::ParameterValue(std::vector<std::string>{ "test_plugin" }));
	options.param_overrides.emplace_back("MujocoPlugins.test_plugin.type",
	                                     rclcpp::ParameterValue(std::string("mujoco_ros/TestPlugin")));
	harness_.Start(options);
	EXPECT_EQ(harness_.handle().core().ReadyPluginCount(), 1u);
	EXPECT_GT(harness_.handle().core().plugin_generation().value(), 0u);
	// The sensor hub is the one of the running server.
	EXPECT_NO_THROW(harness_.sensors());
}

#endif
