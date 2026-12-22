#include <mujoco_nexus/core_log.hpp>
#include <mujoco_nexus/middleware/middleware_core.hpp>
#include <mujoco_nexus/ros/ros_version.hpp>
#include <mujoco_nexus/ros/studio/studio_ros_harness.hpp>
#include <mujoco_ros_msgs/srv/get_sim_info.hpp>
#include <mujoco_ros_msgs/srv/set_pause.hpp>
#include <mujoco_ros_testing_utils/ros_client_test_helpers.hpp>
#include <mujoco_ros_testing_utils/spinning_client_node.hpp>

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <rcutils/logging.h>

#include <sys/wait.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <thread>
#include <vector>

#if MJR_ROS_VERSION == ROS_2

using mujoco_nexus::ros::studio::testing::StudioRosHarness;
using mujoco_nexus::ros::studio::testing::StudioRosHarnessOptions;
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

struct RosLogLine
{
	std::string logger;
	int severity;
	std::string text;
};

std::mutex g_ros_log_mutex;
std::vector<RosLogLine> g_ros_log_lines;

void CaptureRosLog(const rcutils_log_location_t * /*location*/, int severity, const char *name,
                   rcutils_time_point_value_t /*timestamp*/, const char *format, va_list *args)
{
	va_list copy;
	va_copy(copy, *args);
	char text[2048];
	std::vsnprintf(text, sizeof(text), format, copy);
	va_end(copy);
	std::lock_guard<std::mutex> lock(g_ros_log_mutex);
	g_ros_log_lines.push_back({ name != nullptr ? name : "", severity, text });
}

// Replaces the ROS 2 console output handler for its lifetime.
class RosLogCapture
{
public:
	RosLogCapture() : previous_(rcutils_logging_get_output_handler())
	{
		{
			std::lock_guard<std::mutex> lock(g_ros_log_mutex);
			g_ros_log_lines.clear();
		}
		rcutils_logging_set_output_handler(&CaptureRosLog);
	}
	~RosLogCapture() { rcutils_logging_set_output_handler(previous_); }
	RosLogCapture(const RosLogCapture &)            = delete;
	RosLogCapture &operator=(const RosLogCapture &) = delete;

	bool Saw(const std::string &logger, int severity, const std::string &text) const
	{
		std::lock_guard<std::mutex> lock(g_ros_log_mutex);
		for (const auto &line : g_ros_log_lines) {
			if (line.logger == logger && line.severity == severity && line.text == text) {
				return true;
			}
		}
		return false;
	}
	bool SawText(const std::string &text) const
	{
		std::lock_guard<std::mutex> lock(g_ros_log_mutex);
		for (const auto &line : g_ros_log_lines) {
			if (line.text.find(text) != std::string::npos) {
				return true;
			}
		}
		return false;
	}

private:
	rcutils_logging_output_handler_t previous_;
};

} // namespace

// Middleware Core log lines reach the ROS logger only while the ROS Simulation Server runs.
TEST_F(StudioRosHarnessTest, CoreLogRoutesToRosLoggerWhileServing)
{
	harness_.Start(PendulumOptions());
	RosLogCapture capture;
	EXPECT_TRUE(mujoco_nexus::CoreLogDebugEnabled()) << "the ROS logger level must filter Core debug lines";
	mujoco_nexus::CoreLog(mujoco_nexus::CoreLogLevel::Warn, "core-log-while-serving");
	mujoco_nexus::CoreLog(mujoco_nexus::CoreLogLevel::Info, "core-info-while-serving");
	EXPECT_TRUE(capture.Saw("mujoco_server", RCUTILS_LOG_SEVERITY_WARN, "core-log-while-serving"));
	EXPECT_TRUE(capture.Saw("mujoco_server", RCUTILS_LOG_SEVERITY_INFO, "core-info-while-serving"));

	harness_.Shutdown();
	EXPECT_FALSE(mujoco_nexus::CoreLogDebugEnabled());
	mujoco_nexus::CoreLog(mujoco_nexus::CoreLogLevel::Warn, "core-log-after-shutdown");
	EXPECT_FALSE(capture.SawText("core-log-after-shutdown")) << "the ROS sink outlived the server";
}

// A second server in the same process is refused while the first runs; its exit must leave the running server's
// Core log route in place.
TEST_F(StudioRosHarnessTest, RefusedOverlappingServerKeepsTheCoreLogRoute)
{
	harness_.Start(PendulumOptions());
	RosLogCapture capture;
	{
		StudioRosHarness overlapping;
		auto options      = PendulumOptions();
		options.node_name = "mujoco_server_overlap";
		EXPECT_THROW(overlapping.Start(options), std::runtime_error);
	}
	EXPECT_TRUE(mujoco_nexus::CoreLogDebugEnabled()) << "the refused server turned Core debug lines off";
	mujoco_nexus::CoreLog(mujoco_nexus::CoreLogLevel::Warn, "core-log-after-refused-overlap");
	EXPECT_TRUE(capture.Saw("mujoco_server", RCUTILS_LOG_SEVERITY_WARN, "core-log-after-refused-overlap"))
	    << "the refused server reset the Core log sink of the running one";
}

// Removes the display variables for one test and restores them, so later tests in the process keep their X display.
class ScopedNoDisplay
{
public:
	ScopedNoDisplay()
	{
		for (const char *name : kNames) {
			const char *value = std::getenv(name);
			saved_.emplace_back(name, value != nullptr ? std::optional<std::string>(value) : std::nullopt);
			unsetenv(name);
		}
	}
	~ScopedNoDisplay()
	{
		for (const auto &[name, value] : saved_) {
			if (value.has_value()) {
				setenv(name.c_str(), value->c_str(), 1);
			}
		}
	}
	ScopedNoDisplay(const ScopedNoDisplay &)            = delete;
	ScopedNoDisplay &operator=(const ScopedNoDisplay &) = delete;

private:
	static constexpr const char *kNames[] = { "DISPLAY", "WAYLAND_DISPLAY", "XDG_SESSION_TYPE" };
	std::vector<std::pair<std::string, std::optional<std::string>>> saved_;
};

// Product headless with offscreen cameras on creates Filament, which must not need a display server. A missing Vulkan
// ICD fails this test on purpose: the image has to provide one (lavapipe or a GPU driver), so the start cannot be
// skipped.
TEST_F(StudioRosHarnessTest, HeadlessStartsWithoutDisplay)
{
	ScopedNoDisplay no_display;
	ASSERT_EQ(std::getenv("DISPLAY"), nullptr);
	ASSERT_EQ(std::getenv("WAYLAND_DISPLAY"), nullptr);

	auto options     = PendulumOptions();
	options.headless = true;
	options.param_overrides.emplace_back("render_offscreen", rclcpp::ParameterValue(true));
	harness_.Start(options);
	EXPECT_TRUE(harness_.ready());
	harness_.Shutdown();
}

// Filament ends the process when no Vulkan device exists, and the probe result is cached per process, so the missing
// ICD case (a backend is required: offscreen on) runs the start test in a child process whose loader finds no driver.
// The child must fail through the harness error path (gtest exit code 1, probe reason printed), not by an abort or
// segfault.
TEST(StudioRosHarnessNoVulkan, HeadlessStartsWithoutDisplayFailsLoudWithoutVulkanIcd)
{
	char self[4096]      = {};
	const ssize_t length = readlink("/proc/self/exe", self, sizeof(self) - 1);
	ASSERT_GT(length, 0);
	const std::string command =
	    "VK_ICD_FILENAMES=/nonexistent/no_vulkan_icd.json VK_DRIVER_FILES=/nonexistent/no_vulkan_icd.json '" +
	    std::string(self, static_cast<std::size_t>(length)) +
	    "' --gtest_filter=StudioRosHarnessTest.HeadlessStartsWithoutDisplay 2>&1";
	FILE *pipe = popen(command.c_str(), "r");
	ASSERT_NE(pipe, nullptr);
	std::string output;
	char buffer[512];
	while (std::fgets(buffer, sizeof(buffer), pipe) != nullptr) {
		output += buffer;
	}
	const int status = pclose(pipe);

	ASSERT_TRUE(WIFEXITED(status)) << "the child was killed by a signal (Filament abort?):\n" << output;
	EXPECT_EQ(WEXITSTATUS(status), 1) << output;
	EXPECT_NE(output.find("Vulkan rendering is unavailable: "), std::string::npos) << output;
	EXPECT_NE(output.find("no Vulkan ICD is installed"), std::string::npos) << output;
	EXPECT_EQ(output.find("FEngine"), std::string::npos) << "Filament started although no Vulkan device exists:\n"
	                                                     << output;
}

// Child half of HeadlessNoOffscreenStartsWithoutDisplayAndWithoutBackend; also a plain no-display start where a driver
// exists. Headless with render_offscreen off needs no render backend, so the server is ready and publishes no cameras.
TEST_F(StudioRosHarnessTest, HeadlessNoOffscreenStartsWithoutDisplay)
{
	ScopedNoDisplay no_display;
	ASSERT_EQ(std::getenv("DISPLAY"), nullptr);
	ASSERT_EQ(std::getenv("WAYLAND_DISPLAY"), nullptr);

	auto options     = PendulumOptions();
	options.headless = true;
	options.param_overrides.emplace_back("render_offscreen", rclcpp::ParameterValue(false));
	harness_.Start(options);
	ASSERT_TRUE(harness_.ready());

	testing::SpinningClientNode client("harness_no_backend_client");
	for (const auto &topic : testing::get_available_topics_for_test(client.get())) {
		EXPECT_EQ(topic.name.find("/cameras/"), std::string::npos) << topic.name << " is a camera topic";
	}
	harness_.Shutdown();
}

// Headless with offscreen off creates no Filament and probes no Vulkan, so it must start where no Vulkan driver
// exists at all: the child process sees no ICD, and neither the loud probe error nor Filament may appear.
TEST(StudioRosHarnessNoVulkan, HeadlessNoOffscreenStartsWithoutDisplayAndWithoutBackend)
{
	char self[4096]      = {};
	const ssize_t length = readlink("/proc/self/exe", self, sizeof(self) - 1);
	ASSERT_GT(length, 0);
	const std::string command =
	    "VK_ICD_FILENAMES=/nonexistent/no_vulkan_icd.json VK_DRIVER_FILES=/nonexistent/no_vulkan_icd.json '" +
	    std::string(self, static_cast<std::size_t>(length)) +
	    "' --gtest_filter=StudioRosHarnessTest.HeadlessNoOffscreenStartsWithoutDisplay 2>&1";
	FILE *pipe = popen(command.c_str(), "r");
	ASSERT_NE(pipe, nullptr);
	std::string output;
	char buffer[512];
	while (std::fgets(buffer, sizeof(buffer), pipe) != nullptr) {
		output += buffer;
	}
	const int status = pclose(pipe);

	ASSERT_TRUE(WIFEXITED(status)) << "the child was killed by a signal (Filament abort?):\n" << output;
	EXPECT_EQ(WEXITSTATUS(status), 0) << output;
	EXPECT_NE(output.find("[  PASSED  ] 1 test"), std::string::npos) << "the child ran no test:\n" << output;
	EXPECT_EQ(output.find("Vulkan rendering is unavailable"), std::string::npos) << output;
	EXPECT_EQ(output.find("FEngine"), std::string::npos) << "Filament started although no backend is needed:\n"
	                                                     << output;
}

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
// loud instead of hanging; the harness stays usable afterwards. A ready_gate holds readiness so a fast load cannot
// win the race against a short start_timeout on CI.
TEST_F(StudioRosHarnessTest, HarnessStartTimeoutFailsLoudAndAllowsRestart)
{
	auto gate             = std::make_shared<std::atomic<bool>>(false);
	auto options          = PendulumOptions();
	options.start_timeout = 50ms;
	options.ready_gate    = gate;
	EXPECT_THROW(harness_.Start(options), std::runtime_error);
	EXPECT_FALSE(harness_.ready());

	gate->store(true);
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
	                                     rclcpp::ParameterValue(std::string("mujoco_nexus_ros/TestPlugin")));
	harness_.Start(options);
	EXPECT_EQ(harness_.handle().core().ReadyPluginCount(), 1u);
	EXPECT_GT(harness_.handle().core().plugin_generation().value(), 0u);
	// The sensor hub is the one of the running server.
	EXPECT_NO_THROW(harness_.sensors());
}

#endif
