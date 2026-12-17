/*********************************************************************
 * Software License Agreement (BSD 3-Clause License)
 *
 *  Copyright (c) 2022-2026, Bielefeld University
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of Bielefeld University nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *********************************************************************/

/* Authors: David P. Leins */

// Product camera paths on the ROS Simulation Server (Studio host, in-process via StudioRosHarness): the ROS camera
// streams a model camera publishes (topics, planes, encodings, cadence, stamps, demand) and the offscreen frames a
// plugin gets from the server context. The host owns the offscreen cameras; the client node only subscribes.

#include <gtest/gtest.h>

#include <mujoco_nexus/ros/common_types.hpp>
#include <mujoco_nexus/middleware/middleware_core.hpp>
#include <mujoco_nexus/render_backend.hpp>
#include <mujoco_nexus/rendering/frame_capacity.hpp>
#include <mujoco_nexus/rendering/render_backend_interface.hpp>
#include <mujoco_nexus/rendering/render_core.hpp>
#include <mujoco_nexus/rendering/render_snapshot.hpp>
#include <mujoco_nexus/ros/ros_version.hpp>
#include <mujoco_nexus/ros/studio/studio_ros_harness.hpp>
#include <mujoco_nexus/ros/util.hpp>
#include <mujoco_ros_testing_utils/ros_client_test_helpers.hpp>
#include <mujoco_ros_testing_utils/spinning_client_node.hpp>

#include "test_plugin/test_plugin.hpp"

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <functional>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#if MJR_ROS_VERSION == ROS_2

using namespace mujoco_nexus;
using namespace mujoco_nexus::ros;
using mujoco_nexus::ros::studio::testing::StudioRosHarness;
using mujoco_nexus::ros::studio::testing::StudioRosHarnessOptions;
using namespace std::chrono_literals;

namespace {

using Image      = sensor_msgs::msg::Image;
using CameraInfo = sensor_msgs::msg::CameraInfo;
using Params     = std::vector<std::pair<std::string, rclcpp::ParameterValue>>;

// Default camera size is the model's offwidth x offheight when cam_config has no width/height.
constexpr unsigned kWidth          = 7;
constexpr unsigned kHeight         = 4;
constexpr std::int64_t kTimestepNs = 1000000;

std::string CameraWorld()
{
	return std::string(TEST_RESOURCES_DIR) + "/studio_camera_world.xml";
}

#if OFFSCREEN_RENDER_BACKEND == MJRF_BACKEND
std::int64_t StampNs(const builtin_interfaces::msg::Time &stamp)
{
	return static_cast<std::int64_t>(stamp.sec) * 1000000000LL + static_cast<std::int64_t>(stamp.nanosec);
}
#endif

/// Messages of one topic, as the subscriber callback thread delivers them.
template <typename MessageT>
class Collected
{
public:
	void Add(const MessageT &message)
	{
		std::lock_guard<std::mutex> lock(mutex_);
		messages_.push_back(message);
	}
	std::size_t size() const
	{
		std::lock_guard<std::mutex> lock(mutex_);
		return messages_.size();
	}
	std::vector<MessageT> Snapshot() const
	{
		std::lock_guard<std::mutex> lock(mutex_);
		return messages_;
	}

private:
	mutable std::mutex mutex_;
	std::vector<MessageT> messages_;
};

class StudioCameraTest : public ::testing::Test
{
protected:
	void SetUp() override { ASSERT_EQ(setenv("HOME", TEST_STUDIO_HOME, 1), 0); }

	void TearDown() override
	{
		subscriptions_.clear();
		client_.reset();
		harness_.Shutdown();
	}

	/// Starts the server paused, with the host publishing cameras. `cam_config` entries are `cam_config.<camera>.<key>`.
	void StartServer(Params extra = {}, const std::string &model = CameraWorld(), bool render_offscreen = true,
	                 bool headless = true)
	{
		StudioRosHarnessOptions options;
		options.modelfile = model;
		options.headless  = headless;
		options.param_overrides.emplace_back("render_offscreen", rclcpp::ParameterValue(render_offscreen));
		for (auto &param : extra) {
			options.param_overrides.push_back(std::move(param));
		}
		harness_.Start(options);
		client_ = std::make_unique<testing::SpinningClientNode>("camera_test_client");
	}

	static std::pair<std::string, rclcpp::ParameterValue> CamParam(const std::string &key, rclcpp::ParameterValue value)
	{
		return { "cam_config.test_cam." + key, std::move(value) };
	}
	static std::pair<std::string, rclcpp::ParameterValue> StreamParam(mujoco_nexus::ros::rendering::StreamType type)
	{
		return CamParam("stream_type", rclcpp::ParameterValue(static_cast<int>(type)));
	}

	middleware::MiddlewareCore &core() { return harness_.handle().core(); }

	std::string ServerTopic(const std::string &relative) const { return harness_.server_namespace() + "/" + relative; }

	std::set<std::string> TopicNames()
	{
		std::set<std::string> names;
		for (const auto &topic : testing::get_available_topics_for_test(client_->get())) {
			names.insert(topic.name);
		}
		return names;
	}

	bool HasTopic(const std::string &name) { return TopicNames().count(name) > 0; }

	bool WaitForTopic(const std::string &name)
	{
		const auto deadline = std::chrono::steady_clock::now() + 5s;
		while (!HasTopic(name) && std::chrono::steady_clock::now() < deadline) {
			std::this_thread::sleep_for(10ms);
		}
		return HasTopic(name);
	}

	std::shared_ptr<Collected<Image>> SubscribeImage(const std::string &topic)
	{
		auto collected = std::make_shared<Collected<Image>>();
		subscriptions_.push_back(client_->get()->create_subscription<Image>(
		    topic, rclcpp::SensorDataQoS(),
		    [collected](const Image::ConstSharedPtr message) { collected->Add(*message); }));
		return collected;
	}

	std::shared_ptr<Collected<CameraInfo>> SubscribeInfo(const std::string &topic)
	{
		auto collected = std::make_shared<Collected<CameraInfo>>();
		subscriptions_.push_back(client_->get()->create_subscription<CameraInfo>(
		    topic, rclcpp::SensorDataQoS(),
		    [collected](const CameraInfo::ConstSharedPtr message) { collected->Add(*message); }));
		return collected;
	}

	/// Steps the paused simulation in small batches until `done` holds. The camera publisher notices a new subscriber
	/// on its own thread, so a few batches with wall time between them are needed before the first frame.
	bool StepUntil(const std::function<bool()> &done, std::chrono::seconds timeout = 10s, int batch = 5)
	{
		const auto deadline = std::chrono::steady_clock::now() + timeout;
		while (!done() && std::chrono::steady_clock::now() < deadline) {
			core().Step(batch, true);
			std::this_thread::sleep_for(5ms);
		}
		return done();
	}

	double SimTime()
	{
		double time = 0.0;
		harness_.handle().WithBorrowedModel([&](const mjModel *, const mjData *data) { time = data->time; });
		return time;
	}

	StudioRosHarness harness_;
	std::unique_ptr<testing::SpinningClientNode> client_;
	std::vector<std::shared_ptr<void>> subscriptions_;
};

struct StreamExpectation
{
	mujoco_nexus::ros::rendering::StreamType type;
	std::set<std::string> planes;
};

} // namespace

#if OFFSCREEN_RENDER_BACKEND == MJRF_BACKEND
// --- Topics a camera advertises per stream type ----------------------------------------------------------------

class StudioCameraTopicsTest : public StudioCameraTest, public ::testing::WithParamInterface<StreamExpectation>
{};

TEST_P(StudioCameraTopicsTest, AdvertisesImageAndInfoForExactlyTheConfiguredPlanes)
{
	StartServer({ StreamParam(GetParam().type) });

	for (const std::string plane : { "rgb", "depth", "segmented" }) {
		const bool expected = GetParam().planes.count(plane) > 0;
		for (const std::string leaf : { "image_raw", "camera_info" }) {
			const std::string topic = ServerTopic("cameras/test_cam/" + plane + "/" + leaf);
			if (expected) {
				EXPECT_TRUE(WaitForTopic(topic)) << topic << " is not advertised";
			} else {
				EXPECT_FALSE(HasTopic(topic)) << topic << " is advertised for a plane the camera does not publish";
			}
		}
	}
}

INSTANTIATE_TEST_SUITE_P(
    StreamTypes, StudioCameraTopicsTest,
    ::testing::Values(StreamExpectation{ mujoco_nexus::ros::rendering::StreamType::RGB, { "rgb" } },
                      StreamExpectation{ mujoco_nexus::ros::rendering::StreamType::DEPTH, { "depth" } },
                      StreamExpectation{ mujoco_nexus::ros::rendering::StreamType::SEGMENTED, { "segmented" } },
                      StreamExpectation{ mujoco_nexus::ros::rendering::StreamType::RGB_D, { "rgb", "depth" } },
                      StreamExpectation{ mujoco_nexus::ros::rendering::StreamType::RGB_S, { "rgb", "segmented" } },
                      StreamExpectation{ mujoco_nexus::ros::rendering::StreamType::DEPTH_S, { "depth", "segmented" } },
                      StreamExpectation{ mujoco_nexus::ros::rendering::StreamType::RGB_D_S,
                                         { "rgb", "depth", "segmented" } }),
    [](const ::testing::TestParamInfo<StreamExpectation> &info) {
	    std::string name;
	    for (const auto &plane : info.param.planes) {
		    name += (name.empty() ? "" : "_") + plane;
	    }
	    return name;
    });

TEST_F(StudioCameraTest, Default_Cam_Settings)
{
	StartServer();

	// No cam_config: the camera publishes RGB only, under cameras/<name>.
	EXPECT_TRUE(WaitForTopic(ServerTopic("cameras/test_cam/rgb/image_raw")));
	EXPECT_TRUE(WaitForTopic(ServerTopic("cameras/test_cam/rgb/camera_info")));
	EXPECT_FALSE(HasTopic(ServerTopic("cameras/test_cam/depth/image_raw")));
	EXPECT_FALSE(HasTopic(ServerTopic("cameras/test_cam/segmented/image_raw")));

	auto images = SubscribeImage(ServerTopic("cameras/test_cam/rgb/image_raw"));
	ASSERT_TRUE(StepUntil([&] { return images->size() >= 1; })) << "no image on the default camera topic";
	const auto image = images->Snapshot().front();
	EXPECT_EQ(image.encoding, sensor_msgs::image_encodings::RGB8);
	EXPECT_EQ(image.width, kWidth);
	EXPECT_EQ(image.height, kHeight);
}

TEST_F(StudioCameraTest, Resolution_Settings)
{
	StartServer({ CamParam("width", rclcpp::ParameterValue(640)), CamParam("height", rclcpp::ParameterValue(480)) });

	auto images = SubscribeImage(ServerTopic("cameras/test_cam/rgb/image_raw"));
	ASSERT_TRUE(StepUntil([&] { return images->size() >= 1; }));
	const auto image = images->Snapshot().front();
	EXPECT_EQ(image.width, 640u) << "cam_config.width must set the published image width";
	EXPECT_EQ(image.height, 480u) << "cam_config.height must set the published image height";
}

TEST_F(StudioCameraTest, PerCameraResolutions_Independent)
{
	const std::string model = std::string(TEST_RESOURCES_DIR) + "/studio_two_camera_world.xml";
	StartServer({ { "cam_config.overview.width", rclcpp::ParameterValue(16) },
	              { "cam_config.overview.height", rclcpp::ParameterValue(12) },
	              { "cam_config.wrist.width", rclcpp::ParameterValue(32) },
	              { "cam_config.wrist.height", rclcpp::ParameterValue(24) } },
	            model);

	auto overview = SubscribeImage(ServerTopic("cameras/overview/rgb/image_raw"));
	auto wrist    = SubscribeImage(ServerTopic("cameras/wrist/rgb/image_raw"));
	ASSERT_TRUE(StepUntil([&] { return overview->size() >= 1 && wrist->size() >= 1; }));
	const auto overview_image = overview->Snapshot().front();
	const auto wrist_image    = wrist->Snapshot().front();
	EXPECT_EQ(overview_image.width, 16u);
	EXPECT_EQ(overview_image.height, 12u);
	EXPECT_EQ(wrist_image.width, 32u);
	EXPECT_EQ(wrist_image.height, 24u);
}

TEST_F(StudioCameraTest, Stream_BaseTopic_Relative)
{
	StartServer({ StreamParam(mujoco_nexus::ros::rendering::StreamType::RGB_D_S),
	              CamParam("topic", rclcpp::ParameterValue("alt_topic")) });

	for (const std::string plane : { "rgb", "depth", "segmented" }) {
		EXPECT_TRUE(WaitForTopic(ServerTopic("alt_topic/" + plane + "/image_raw")));
		EXPECT_TRUE(WaitForTopic(ServerTopic("alt_topic/" + plane + "/camera_info")));
	}
	EXPECT_FALSE(HasTopic(ServerTopic("cameras/test_cam/rgb/image_raw"))) << "the default base topic must be replaced";
}

TEST_F(StudioCameraTest, Stream_BaseTopic_Absolute)
{
	StartServer({ StreamParam(mujoco_nexus::ros::rendering::StreamType::RGB_D_S),
	              CamParam("topic", rclcpp::ParameterValue("/alt_topic")) });

	for (const std::string plane : { "rgb", "depth", "segmented" }) {
		EXPECT_TRUE(WaitForTopic("/alt_topic/" + plane + "/image_raw"));
		EXPECT_TRUE(WaitForTopic("/alt_topic/" + plane + "/camera_info"));
	}
	EXPECT_FALSE(HasTopic(ServerTopic("alt_topic/rgb/image_raw")))
	    << "an absolute base topic ignores the server namespace";
}

struct AlternativeName
{
	mujoco_nexus::ros::rendering::StreamType type;
	std::string key;
	std::string name;
	std::string default_plane;
};

class StudioCameraAlternativeNameTest : public StudioCameraTest, public ::testing::WithParamInterface<AlternativeName>
{};

TEST_P(StudioCameraAlternativeNameTest, PlaneIsPublishedUnderTheConfiguredName)
{
	const auto &param = GetParam();
	StartServer({ StreamParam(param.type), CamParam(param.key, rclcpp::ParameterValue(param.name)) });

	EXPECT_TRUE(WaitForTopic(ServerTopic("cameras/test_cam/" + param.name + "/image_raw")));
	EXPECT_TRUE(WaitForTopic(ServerTopic("cameras/test_cam/" + param.name + "/camera_info")));
	EXPECT_FALSE(HasTopic(ServerTopic("cameras/test_cam/" + param.default_plane + "/image_raw")));
}

INSTANTIATE_TEST_SUITE_P(
    Planes, StudioCameraAlternativeNameTest,
    ::testing::Values(
        AlternativeName{ mujoco_nexus::ros::rendering::StreamType::RGB, "name_rgb", "alt_rgb", "rgb" },
        AlternativeName{ mujoco_nexus::ros::rendering::StreamType::DEPTH, "name_depth", "alt_depth", "depth" },
        AlternativeName{ mujoco_nexus::ros::rendering::StreamType::SEGMENTED, "name_segment", "alt_seg", "segmented" }),
    [](const ::testing::TestParamInfo<AlternativeName> &info) { return info.param.default_plane; });

// --- What a published frame carries ----------------------------------------------------------------------------

TEST_F(StudioCameraTest, RGB_Published_Correctly)
{
	StartServer({ CamParam("frequency", rclcpp::ParameterValue(30.0)) });

	auto images = SubscribeImage(ServerTopic("cameras/test_cam/rgb/image_raw"));
	auto infos  = SubscribeInfo(ServerTopic("cameras/test_cam/rgb/camera_info"));
	ASSERT_TRUE(StepUntil([&] { return images->size() >= 1 && infos->size() >= 1; }))
	    << "no RGB image and info published";

	const auto image = images->Snapshot().front();
	const auto info  = infos->Snapshot().front();
	EXPECT_EQ(image.header.frame_id, "test_cam_optical_frame");
	EXPECT_EQ(image.width, kWidth);
	EXPECT_EQ(image.height, kHeight);
	EXPECT_EQ(image.encoding, sensor_msgs::image_encodings::RGB8);
	EXPECT_EQ(image.step, kWidth * 3);
	EXPECT_EQ(image.data.size(), kWidth * kHeight * 3);

	EXPECT_EQ(info.header.frame_id, "test_cam_optical_frame");
	EXPECT_EQ(info.width, kWidth);
	EXPECT_EQ(info.height, kHeight);
	EXPECT_DOUBLE_EQ(info.k[2], (kWidth - 1) / 2.0);
	EXPECT_DOUBLE_EQ(info.k[5], (kHeight - 1) / 2.0);

	// Stamped with the simulation time of the capture: whole timesteps, never ahead of the simulation.
	const auto stamp = StampNs(image.header.stamp);
	EXPECT_GT(stamp, 0);
	EXPECT_EQ(stamp % kTimestepNs, 0) << "stamp " << stamp << " ns is not a whole number of timesteps";
	EXPECT_LE(stamp, util::simTimeToNanoseconds(SimTime()));
	// Info and image of one capture share the stamp: find the info that matches the image.
	const auto all_infos = infos->Snapshot();
	EXPECT_TRUE(std::any_of(all_infos.begin(), all_infos.end(), [&](const CameraInfo &candidate) {
		return StampNs(candidate.header.stamp) == stamp;
	})) << "no camera_info carries the stamp of the first image";
}

TEST_F(StudioCameraTest, Cam_Timing_Correct)
{
	constexpr double kHz = 30.0;
	StartServer({ CamParam("frequency", rclcpp::ParameterValue(kHz)) });

	auto images = SubscribeImage(ServerTopic("cameras/test_cam/rgb/image_raw"));
	ASSERT_TRUE(StepUntil([&] { return images->size() >= 1; })) << "no first image";

	// One step at a time from here, so every capture is a separate simulation instant. The next image is due one
	// period of simulation time after the last delivered one.
	const std::int64_t period_ns = static_cast<std::int64_t>(1e9 / kHz);
	const auto first_count       = images->size();
	for (int step = 0; step < 250; ++step) {
		core().Step(1, true);
	}
	ASSERT_TRUE(StepUntil([&] { return images->size() >= first_count + 4; }, 10s, 1))
	    << "images stopped at " << images->size();

	const auto received = images->Snapshot();
	for (std::size_t index = 1; index < received.size(); ++index) {
		const auto previous = StampNs(received[index - 1].header.stamp);
		const auto current  = StampNs(received[index].header.stamp);
		EXPECT_GE(current - previous, period_ns) << "image " << index << " arrived before a full period passed";
	}
	EXPECT_LE(static_cast<double>(received.size()), SimTime() * kHz + 2.0)
	    << "the camera published faster than its frequency";
}

TEST_F(StudioCameraTest, RGB_Image_Dtype)
{
	StartServer();
	auto images = SubscribeImage(ServerTopic("cameras/test_cam/rgb/image_raw"));
	ASSERT_TRUE(StepUntil([&] { return images->size() >= 1; }));
	const auto image = images->Snapshot().front();
	EXPECT_EQ(image.encoding, sensor_msgs::image_encodings::RGB8);
	EXPECT_EQ(image.data.size(), kWidth * kHeight * 3);
}

TEST_F(StudioCameraTest, DEPTH_Image_Dtype)
{
	StartServer({ StreamParam(mujoco_nexus::ros::rendering::StreamType::DEPTH) });
	auto images = SubscribeImage(ServerTopic("cameras/test_cam/depth/image_raw"));
	ASSERT_TRUE(StepUntil([&] { return images->size() >= 1; }));
	const auto image = images->Snapshot().front();
	EXPECT_EQ(image.width, kWidth);
	EXPECT_EQ(image.height, kHeight);
	EXPECT_EQ(image.encoding, sensor_msgs::image_encodings::TYPE_32FC1);
	EXPECT_EQ(image.data.size(), kWidth * kHeight * sizeof(float));
}

TEST_F(StudioCameraTest, SEGMENTED_Image_Dtype)
{
	StartServer({ StreamParam(mujoco_nexus::ros::rendering::StreamType::SEGMENTED) });
	auto images = SubscribeImage(ServerTopic("cameras/test_cam/segmented/image_raw"));
	ASSERT_TRUE(StepUntil([&] { return images->size() >= 1; }));
	const auto image = images->Snapshot().front();
	EXPECT_EQ(image.width, kWidth);
	EXPECT_EQ(image.height, kHeight);
	EXPECT_EQ(image.encoding, sensor_msgs::image_encodings::RGB8);
	EXPECT_EQ(image.data.size(), kWidth * kHeight * 3);
}

TEST(RosTimestamp, PreservesIntegerNanoseconds)
{
	constexpr std::int64_t expected_nanoseconds = 2093999999;
	EXPECT_EQ(util::toRosTime(expected_nanoseconds).nanoseconds(), expected_nanoseconds);
}

// The stamp is the simulation time in whole nanoseconds. A timestep whose seconds do not survive a trip through a
// double-seconds-to-nanoseconds conversion exposes any truncation on the way to the ROS stamp.
TEST_F(StudioCameraTest, ImageStampKeepsSimulationTimeNanoseconds)
{
	StartServer({}, std::string(TEST_RESOURCES_DIR) + "/studio_camera_world_coarse_step.xml");

	auto images = SubscribeImage(ServerTopic("cameras/test_cam/rgb/image_raw"));
	ASSERT_TRUE(StepUntil([&] { return images->size() >= 1; }, 10s, 1));

	const auto stamp = StampNs(images->Snapshot().front().header.stamp);
	ASSERT_GT(stamp, 0);
	const std::int64_t coarse_step_ns = util::simTimeToNanoseconds(2.094);
	ASSERT_EQ(coarse_step_ns, 2094000000);
	ASSERT_NE(static_cast<std::int64_t>(2.094 * 1e9), coarse_step_ns)
	    << "the timestep must not round-trip through double seconds without nanosecond loss";
	EXPECT_EQ(stamp % coarse_step_ns, 0) << "stamp " << stamp << " ns is not a whole number of 2.094 s timesteps";
}

// --- Demand ----------------------------------------------------------------------------------------------------

// With RGB and depth configured, a subscriber on RGB alone gets RGB frames; the depth plane starts when its own
// subscriber appears later.
TEST_F(StudioCameraTest, PlaneStartsWhenItsSubscriberAppears)
{
	StartServer({ StreamParam(mujoco_nexus::ros::rendering::StreamType::RGB_D) });
	ASSERT_TRUE(WaitForTopic(ServerTopic("cameras/test_cam/rgb/image_raw")));
	ASSERT_TRUE(WaitForTopic(ServerTopic("cameras/test_cam/depth/image_raw")));

	auto rgb = SubscribeImage(ServerTopic("cameras/test_cam/rgb/image_raw"));
	ASSERT_TRUE(StepUntil([&] { return rgb->size() >= 1; })) << "no RGB image with only the RGB plane subscribed";
	EXPECT_EQ(rgb->Snapshot().front().encoding, sensor_msgs::image_encodings::RGB8);

	auto depth = SubscribeImage(ServerTopic("cameras/test_cam/depth/image_raw"));
	ASSERT_TRUE(StepUntil([&] { return depth->size() >= 1; })) << "the depth plane did not start for a new subscriber";
	EXPECT_EQ(depth->Snapshot().front().encoding, sensor_msgs::image_encodings::TYPE_32FC1);
}

// The common desktop path (launch default): a visible Studio window (OpenGL UI context on the X display) beside the
// host's Vulkan offscreen context in one process. Needs WITH_GUI=ON, an X display, and a GLX FBConfig (Xvfb must be
// started with a 24-bit screen).
TEST_F(StudioCameraTest, VisibleStudioWithOffscreenPublishesImages)
{
#if RENDER_BACKEND != GLFW_BACKEND
	GTEST_SKIP() << "visible Studio needs WITH_GUI=ON";
#else
	const char *display = std::getenv("DISPLAY");
	if (display == nullptr || *display == '\0') {
		GTEST_SKIP() << "a visible Studio needs an X display (run under Xvfb)";
	}
	// Filament's OpenGL UI path needs a GLX FBConfig Xvfb still does not provide (GLXBadFBConfig kills the
	// process via the default X error handler). Keep the case for real displays; skip under CI.
	if (std::getenv("CI") != nullptr) {
		GTEST_SKIP() << "Filament OpenGL visible UI is not reliable under CI Xvfb (GLXBadFBConfig)";
	}
	StartServer({ StreamParam(mujoco_nexus::ros::rendering::StreamType::RGB) }, CameraWorld(),
	            /*render_offscreen=*/true, /*headless=*/false);
	const std::string topic = ServerTopic("cameras/test_cam/rgb/image_raw");
	ASSERT_TRUE(WaitForTopic(topic));
	auto rgb = SubscribeImage(topic);
	ASSERT_TRUE(StepUntil([&] { return rgb->size() >= 2; }, 20s)) << "no offscreen frames beside a visible UI";
	const Image first = rgb->Snapshot().front();
	EXPECT_EQ(first.width, kWidth);
	EXPECT_EQ(first.height, kHeight);
	EXPECT_EQ(first.encoding, sensor_msgs::image_encodings::RGB8);
#endif
}

TEST_F(StudioCameraTest, PluginOffscreenCameraDeliversFrameLeases)
{
	// No ROS camera streams, so the test plugin is the only user of the offscreen host.
	StartServer(
	    { { "MujocoPlugins.names", rclcpp::ParameterValue(std::vector<std::string>{ "test_plugin" }) },
	      { "MujocoPlugins.test_plugin.type", rclcpp::ParameterValue(std::string("mujoco_nexus_ros/TestPlugin")) },
	      { "test_plugin_offscreen_frames", rclcpp::ParameterValue(true) } },
	    CameraWorld(), /*render_offscreen=*/false);
	ASSERT_EQ(core().ReadyPluginCount(), 1U);

	const auto handles = core().GetPluginHandles();
	ASSERT_EQ(handles.size(), 1U);
	const auto read = [&](auto &&func) { return handles.front().WithBackend<TestPlugin>(func); };

	EXPECT_FALSE(read([](TestPlugin &plugin) { return plugin.offscreen_open_failed.load(); }))
	    << "the server hands plugins an offscreen host, so opening a camera must not fail";
	ASSERT_TRUE(StepUntil([&] { return read([](TestPlugin &plugin) { return plugin.saw_lease.load(); }); }))
	    << "the plugin never got an offscreen frame lease";

	EXPECT_GT(read([](TestPlugin &plugin) { return plugin.capture_id.load(); }), 0U);
	const auto lease_time_ns = read([](TestPlugin &plugin) { return plugin.simulation_time_ns.load(); });
	EXPECT_GT(lease_time_ns, 0);
	EXPECT_EQ(lease_time_ns % kTimestepNs, 0);
	EXPECT_LE(lease_time_ns, util::simTimeToNanoseconds(SimTime()));
}
#endif // OFFSCREEN_RENDER_BACKEND == MJRF_BACKEND

TEST_F(StudioCameraTest, OffscreenDisabledPublishesNoCameras)
{
	StartServer({}, CameraWorld(), /*render_offscreen=*/false);
	core().Step(5, true);
	std::this_thread::sleep_for(200ms);
	for (const auto &name : TopicNames()) {
		EXPECT_EQ(name.find("/cameras/"), std::string::npos) << name << " is a camera topic with render_offscreen off";
	}
}

TEST_F(StudioCameraTest, NoRenderPublishesNoCameras)
{
	StartServer({ { "no_render", rclcpp::ParameterValue(true) } });
	core().Step(5, true);
	std::this_thread::sleep_for(200ms);
	for (const auto &name : TopicNames()) {
		EXPECT_EQ(name.find("/cameras/"), std::string::npos) << name << " is a camera topic with no_render set";
	}
}

#if OFFSCREEN_RENDER_BACKEND == MJRF_BACKEND
namespace {

std::shared_ptr<mjModel> RgbDepthSharedPassModel()
{
	const char *xml = "<mujoco><visual><global offwidth=\"32\" offheight=\"32\"/></visual>"
	                  "<worldbody><geom type=\"box\" size=\"0.2 0.2 0.2\" rgba=\"1 0 0 1\"/>"
	                  "<camera name=\"camera\" pos=\"0 -2 0\" euler=\"90 0 0\"/></worldbody></mujoco>";
	mjVFS vfs;
	mj_defaultVFS(&vfs);
	mj_addBufferVFS(&vfs, "shared_pass.xml", xml, std::strlen(xml));
	char error[1024] = {};
	auto *model      = mj_loadXML("shared_pass.xml", &vfs, error, sizeof(error));
	mj_deleteVFS(&vfs);
	if (model == nullptr) {
		throw std::runtime_error(error);
	}
	return std::shared_ptr<mjModel>(model, mj_deleteModel);
}

std::vector<std::byte> LatestPlaneBytes(const mujoco_nexus::rendering::FrameBoundary &boundary,
                                        mujoco_nexus::rendering::CameraId camera,
                                        mujoco_nexus::rendering::PlaneKind plane)
{
	auto lease = boundary.AcquireLatest(camera, plane);
	EXPECT_TRUE(lease.has_value());
	if (!lease.has_value()) {
		return {};
	}
	return lease->bytes();
}

} // namespace

TEST(MujocoRender, RgbAndDepthShareOneRender)
{
	const auto model = RgbDepthSharedPassModel();
	mujoco_nexus::rendering::RenderConfiguration configuration;
	configuration.generation   = FrameGeneration(1);
	configuration.frame_layout = mujoco_nexus::rendering::FrameLayout(32, 32);
	auto backend               = mujoco_nexus::rendering::CreateRenderBackend();
	ASSERT_TRUE(backend->Initialize(*model, configuration).ok());

	mujoco_nexus::rendering::FrameBoundary boundary(4);
	ASSERT_TRUE(boundary.Reconfigure(FrameGeneration(1), configuration.frame_layout).ok());

	mujoco_nexus::rendering::RenderSnapshot snapshot;
	snapshot.model_generation = ModelGeneration(1);
	snapshot.model            = model;
	snapshot.data             = std::shared_ptr<mjData>(mj_makeData(model.get()), mj_deleteData);
	mj_forward(model.get(), snapshot.data.get());

	const mujoco_nexus::rendering::CameraDescriptor camera{ mujoco_nexus::rendering::CameraId(1), "camera", 32, 32,
		                                                     mujoco_nexus::rendering::PlaneMask::kRgb |
		                                                         mujoco_nexus::rendering::PlaneMask::kDepth };
	const auto render = [&](mujoco_nexus::rendering::PlaneMask planes) {
		boundary.BeginCapture(ModelGeneration(1), 0, camera.id);
		const auto status = backend->Render(snapshot, camera, planes, boundary);
		EXPECT_TRUE(status.ok()) << status.message;
	};

	render(mujoco_nexus::rendering::PlaneMask::kRgb | mujoco_nexus::rendering::PlaneMask::kDepth);
	const auto shared_rgb   = LatestPlaneBytes(boundary, camera.id, mujoco_nexus::rendering::PlaneKind::kRgb);
	const auto shared_depth = LatestPlaneBytes(boundary, camera.id, mujoco_nexus::rendering::PlaneKind::kDepth);

	render(mujoco_nexus::rendering::PlaneMask::kRgb);
	const auto separate_rgb = LatestPlaneBytes(boundary, camera.id, mujoco_nexus::rendering::PlaneKind::kRgb);
	render(mujoco_nexus::rendering::PlaneMask::kDepth);
	const auto separate_depth = LatestPlaneBytes(boundary, camera.id, mujoco_nexus::rendering::PlaneKind::kDepth);

	EXPECT_TRUE(
	    std::any_of(shared_rgb.begin(), shared_rgb.end(), [](std::byte value) { return value != std::byte{ 0 }; }));
	// Filament RGB is not bit-identical across passes; only the depth plane is a byte-exact contract.
	ASSERT_EQ(shared_rgb.size(), separate_rgb.size());
	EXPECT_TRUE(
	    std::any_of(separate_rgb.begin(), separate_rgb.end(), [](std::byte value) { return value != std::byte{ 0 }; }));
	ASSERT_EQ(shared_depth.size(), separate_depth.size());
	EXPECT_TRUE(shared_depth == separate_depth);
	float nearest = std::numeric_limits<float>::max();
	for (std::size_t offset = 0; offset + sizeof(float) <= shared_depth.size(); offset += sizeof(float)) {
		float value = 0.0F;
		std::memcpy(&value, shared_depth.data() + offset, sizeof(float));
		nearest = std::min(nearest, value);
	}
	EXPECT_LT(nearest, 2.0F) << "box surface is about 1.8 m from the camera";
}
#endif

int main(int argc, char **argv)
{
	rclcpp::init(argc, argv);
	::testing::InitGoogleTest(&argc, argv);
	const int ret = RUN_ALL_TESTS();
	rclcpp::shutdown();
	return ret;
}

#endif
