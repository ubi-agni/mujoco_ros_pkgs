#include <gtest/gtest.h>

#include <mujoco_nexus/middleware/middleware_core.hpp>
#include <mujoco_nexus/ros/offscreen_camera_publisher.hpp>
#include <mujoco_nexus/rendering/offscreen_host.hpp>
#include <mujoco_nexus/ros/ros_two/camera_stream_sink.hpp>
#include <mujoco_nexus/ros/ros_two/server_context.hpp>
#include <mujoco_nexus/ros/sensor_hub.hpp>

#include "middleware_fakes.hpp"
#include "offscreen_probe_backend.hpp"

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include <chrono>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

namespace mujoco_nexus::ros {
namespace {

using middleware::MiddlewareCore;
using mujoco_nexus::middleware::test_support::FakeControlBackend;
using rendering::OffscreenHost;
using rendering::test_support::BackendProbe;
using rendering::test_support::ModelAndData;
using rendering::test_support::ProbeBackend;

struct Received
{
	std::mutex mutex;
	std::optional<sensor_msgs::msg::Image> rgb;
	std::optional<sensor_msgs::msg::CameraInfo> rgb_info;
	std::map<std::string, std::string> static_parents;
};

class CameraStreamSinkTest : public ::testing::Test
{
protected:
	void SetUp() override
	{
		rclcpp::init(0, nullptr);
		server_ = std::make_shared<rclcpp::Node>(
		    "mujoco_server", "/sim",
		    rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true).parameter_overrides(
		        { rclcpp::Parameter("cam_config.cam.stream_type", 3),
		          rclcpp::Parameter("cam_config.cam.frequency", 1000.0) }));
		client_   = std::make_shared<rclcpp::Node>("camera_client");
		executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
		executor_->add_node(server_);
		executor_->add_node(client_);
		spin_ = std::thread([this] { executor_->spin(); });
	}

	void TearDown() override
	{
		rclcpp::shutdown();
		spin_.join();
	}

	template <typename Done>
	bool StepUntil(OffscreenHost &host, mjData &data, Done done)
	{
		const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
		while (std::chrono::steady_clock::now() < deadline) {
			data.time += 0.001;
			host.Submit(data);
			{
				std::lock_guard<std::mutex> lock(received_.mutex);
				if (done()) {
					return true;
				}
			}
			std::this_thread::sleep_for(std::chrono::milliseconds(2));
		}
		return false;
	}

	rclcpp::Node::SharedPtr server_;
	rclcpp::Node::SharedPtr client_;
	rclcpp::Executor::SharedPtr executor_;
	std::thread spin_;
	Received received_;
};

TEST_F(CameraStreamSinkTest, HostCameraPublishesImageInfoAndStaticFrames)
{
	FakeControlBackend backend;
	MiddlewareCore core(backend);
	SensorHub sensors;
	auto probe = std::make_shared<BackendProbe>();
	ModelAndData sim;
	OffscreenHost host(std::make_unique<ProbeBackend>(probe));
	ASSERT_TRUE(host.BindModel(*sim.model, ModelGeneration(1)).ok());
	ros_two::RosServerContext context(*server_, executor_, core, sensors, &host);

	auto rgb_sub = client_->create_subscription<sensor_msgs::msg::Image>(
	    "/sim/mujoco_server/cameras/cam/rgb/image_raw", 1, [this](const sensor_msgs::msg::Image &msg) {
		    std::lock_guard<std::mutex> lock(received_.mutex);
		    received_.rgb = msg;
	    });
	auto info_sub = client_->create_subscription<sensor_msgs::msg::CameraInfo>(
	    "/sim/mujoco_server/cameras/cam/rgb/camera_info", 1, [this](const sensor_msgs::msg::CameraInfo &msg) {
		    std::lock_guard<std::mutex> lock(received_.mutex);
		    received_.rgb_info = msg;
	    });
	auto tf_sub = client_->create_subscription<tf2_msgs::msg::TFMessage>(
	    "/tf_static", rclcpp::QoS(10).transient_local(), [this](const tf2_msgs::msg::TFMessage &msg) {
		    std::lock_guard<std::mutex> lock(received_.mutex);
		    for (const auto &transform : msg.transforms) {
			    received_.static_parents[transform.child_frame_id] = transform.header.frame_id;
		    }
	    });

	{
		OffscreenCameraPublisher publisher(context,
		                                   [&context] { return std::make_unique<ros_two::CameraStreamSink>(context); });
		std::string error;
		ASSERT_TRUE(publisher.Load(sim.model, sim.data, error)) << error;

		ASSERT_TRUE(StepUntil(host, *sim.data, [this] { return received_.rgb && received_.rgb_info; }))
		    << "no image arrived on the host camera topic";
		ASSERT_TRUE(StepUntil(host, *sim.data, [this] {
			return received_.static_parents.count("cam_optical_frame") > 0;
		})) << "camera frames never reached /tf_static";

		std::lock_guard<std::mutex> lock(received_.mutex);
		EXPECT_EQ(received_.rgb->encoding, "rgb8");
		EXPECT_EQ(received_.rgb->width, 8u);
		EXPECT_EQ(received_.rgb->height, 6u);
		EXPECT_EQ(received_.rgb->step, 8u * 3u);
		EXPECT_EQ(received_.rgb->data.size(), 8u * 6u * 3u);
		EXPECT_EQ(received_.rgb->header.frame_id, "cam_optical_frame");
		EXPECT_GT(rclcpp::Time(received_.rgb->header.stamp).nanoseconds(), 0) << "stamped with simulation time";
		EXPECT_EQ(received_.rgb_info->header.frame_id, "cam_optical_frame");
		EXPECT_EQ(received_.rgb_info->width, 8u);
		EXPECT_DOUBLE_EQ(received_.rgb_info->k[2], 3.5);
		EXPECT_DOUBLE_EQ(received_.rgb_info->k[5], 2.5);
		EXPECT_EQ(received_.static_parents["cam_link"], "arm");
		EXPECT_EQ(received_.static_parents["cam_optical_frame"], "cam_link");
	}
	host.Shutdown();
}

} // namespace
} // namespace mujoco_nexus::ros
