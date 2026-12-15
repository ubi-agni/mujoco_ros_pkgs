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

#include <gtest/gtest.h>

#include <mujoco_nexus/middleware/middleware_core.hpp>
#include <mujoco_nexus/ros/studio/studio_ros_harness.hpp>
#include <mujoco_ros_mocap/mocap_plugin.hpp>
#include <mujoco_ros_testing_utils/ros_client_test_helpers.hpp>
#include <mujoco_ros_testing_utils/spinning_client_node.hpp>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <mujoco_ros_msgs/msg/mocap_state.hpp>
#include <mujoco_ros_msgs/srv/set_mocap_state.hpp>
#include <rclcpp/rclcpp.hpp>

#include <chrono>
#include <cstdlib>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

using mujoco_nexus::ros::studio::testing::StudioRosHarness;
using mujoco_nexus::ros::studio::testing::StudioRosHarnessOptions;

namespace {

using MocapState    = mujoco_ros_msgs::msg::MocapState;
using SetMocapState = mujoco_ros_msgs::srv::SetMocapState;

std::string get_mocap_model_path()
{
	return ament_index_cpp::get_package_share_directory("mujoco_ros_mocap") + "/assets/mocap_world.xml";
}

MocapState make_mocap_state(const std::string &body_name, const std::string &frame_id, double x, double y, double z,
                            double qw, double qx = 0.0, double qy = 0.0, double qz = 0.0)
{
	MocapState state;
	state.name.push_back(body_name);
	state.pose.emplace_back();
	state.pose.back().header.frame_id    = frame_id;
	state.pose.back().pose.position.x    = x;
	state.pose.back().pose.position.y    = y;
	state.pose.back().pose.position.z    = z;
	state.pose.back().pose.orientation.w = qw;
	state.pose.back().pose.orientation.x = qx;
	state.pose.back().pose.orientation.y = qy;
	state.pose.back().pose.orientation.z = qz;
	return state;
}

void expect_mocap_pose(const mjModel *model, const mjData *data, const std::string &body_name, double x, double y,
                       double z, double qw, double qx, double qy, double qz)
{
	const int body_id = mj_name2id(model, mjOBJ_BODY, body_name.c_str());
	ASSERT_GE(body_id, 0) << body_name;
	const int mocap_id = model->body_mocapid[body_id];
	ASSERT_GE(mocap_id, 0);
	EXPECT_NEAR(data->mocap_pos[mocap_id * 3], x, 1e-9);
	EXPECT_NEAR(data->mocap_pos[mocap_id * 3 + 1], y, 1e-9);
	EXPECT_NEAR(data->mocap_pos[mocap_id * 3 + 2], z, 1e-9);
	EXPECT_NEAR(data->mocap_quat[mocap_id * 4], qw, 1e-9);
	EXPECT_NEAR(data->mocap_quat[mocap_id * 4 + 1], qx, 1e-9);
	EXPECT_NEAR(data->mocap_quat[mocap_id * 4 + 2], qy, 1e-9);
	EXPECT_NEAR(data->mocap_quat[mocap_id * 4 + 3], qz, 1e-9);
}

} // namespace

class MocapPluginFixture : public ::testing::Test
{
protected:
	void SetUp() override
	{
		ASSERT_EQ(setenv("HOME", TEST_STUDIO_HOME, 1), 0);
		StudioRosHarnessOptions options;
		options.modelfile = get_mocap_model_path();
		options.param_overrides.emplace_back("MujocoPlugins.names",
		                                     rclcpp::ParameterValue(std::vector<std::string>{ "mujoco_ros_mocap" }));
		options.param_overrides.emplace_back("MujocoPlugins.mujoco_ros_mocap.type",
		                                     rclcpp::ParameterValue(std::string("mujoco_nexus_ros_mocap/MocapPlugin")));
		harness_.Start(options);
		client_ = std::make_unique<testing::SpinningClientNode>("mocap_test_client");

		ASSERT_EQ(core().PluginStatistics().size(), 1u);
		ASSERT_EQ(core().ReadyPluginCount(), 1u);
	}

	void TearDown() override
	{
		client_.reset();
		harness_.Shutdown();
	}

	mujoco_nexus::middleware::MiddlewareCore &core() { return harness_.handle().core(); }
	std::string topic_name() const { return harness_.server_namespace() + "/mocap_poses"; }
	std::string service_name() const { return harness_.server_namespace() + "/set_mocap_state"; }

	bool CallSetMocapState(testing::ServiceCall<SetMocapState> &srv)
	{
		return testing::service_call_for_test(client_->get(), service_name(), srv);
	}

	bool WaitForTopic()
	{
		const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
		while (std::chrono::steady_clock::now() < deadline) {
			if (testing::has_topic(testing::get_available_topics_for_test(client_->get()), topic_name())) {
				return true;
			}
			std::this_thread::sleep_for(std::chrono::milliseconds(10));
		}
		return false;
	}

	void PublishMocapState(const MocapState &state)
	{
		auto publisher      = client_->get()->create_publisher<MocapState>(topic_name(), rclcpp::QoS(1));
		const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
		while (publisher->get_subscription_count() == 0 && std::chrono::steady_clock::now() < deadline) {
			std::this_thread::sleep_for(std::chrono::milliseconds(10));
		}
		ASSERT_GT(publisher->get_subscription_count(), 0u) << "Mocap plugin never subscribed to " << topic_name();
		publisher->publish(state);
		std::this_thread::sleep_for(std::chrono::milliseconds(100));
	}

	StudioRosHarness harness_;
	std::unique_ptr<testing::SpinningClientNode> client_;
};

TEST_F(MocapPluginFixture, PluginLoaded)
{
	EXPECT_EQ(core().PluginStatistics().front().type, "mujoco_nexus_ros_mocap/MocapPlugin");
}

TEST_F(MocapPluginFixture, TopicAndServiceCreated)
{
	EXPECT_TRUE(WaitForTopic());
	EXPECT_TRUE(testing::service_exists(client_->get(), service_name(), true));
}

TEST_F(MocapPluginFixture, ServiceUpdatesMocapPose)
{
	testing::ServiceCall<SetMocapState> srv;
	srv.request.mocap_state = make_mocap_state("mocap", "world", 1.0, 2.0, 3.0, 2.0);

	ASSERT_TRUE(CallSetMocapState(srv));
	EXPECT_TRUE(srv.response.success);

	ASSERT_TRUE(core().Step(1));
	harness_.handle().WithBorrowedModel(
	    [&](const mjModel *m, const mjData *d) { expect_mocap_pose(m, d, "mocap", 1.0, 2.0, 3.0, 1.0, 0.0, 0.0, 0.0); });
}

TEST_F(MocapPluginFixture, TopicUpdatesMocapPose)
{
	PublishMocapState(make_mocap_state("mocap2", "world", 0.4, 0.5, 0.6, 1.0));

	ASSERT_TRUE(core().Step(10));
	harness_.handle().WithBorrowedModel([&](const mjModel *m, const mjData *d) {
		expect_mocap_pose(m, d, "mocap2", 0.4, 0.5, 0.6, 1.0, 0.0, 0.0, 0.0);
	});
}

TEST_F(MocapPluginFixture, RejectsUnknownBody)
{
	testing::ServiceCall<SetMocapState> srv;
	srv.request.mocap_state = make_mocap_state("unknown_body", "world", 1.0, 2.0, 3.0, 1.0);

	ASSERT_TRUE(CallSetMocapState(srv));
	EXPECT_FALSE(srv.response.success);
}

TEST_F(MocapPluginFixture, RejectsNonWorldFrame)
{
	testing::ServiceCall<SetMocapState> srv;
	srv.request.mocap_state = make_mocap_state("mocap", "map", 1.0, 2.0, 3.0, 1.0);

	ASSERT_TRUE(CallSetMocapState(srv));
	EXPECT_FALSE(srv.response.success);
}

TEST_F(MocapPluginFixture, RejectsNonMocapBody)
{
	testing::ServiceCall<SetMocapState> srv;
	srv.request.mocap_state = make_mocap_state("box", "world", 1.0, 2.0, 3.0, 1.0);

	ASSERT_TRUE(CallSetMocapState(srv));
	EXPECT_FALSE(srv.response.success);
}

int main(int argc, char **argv)
{
	rclcpp::init(argc, argv);
	::testing::InitGoogleTest(&argc, argv);
	const int ret = RUN_ALL_TESTS();
	rclcpp::shutdown();
	return ret;
}
