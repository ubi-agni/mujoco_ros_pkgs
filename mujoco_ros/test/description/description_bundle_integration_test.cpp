/*********************************************************************
 * Software License Agreement (BSD 3-Clause License)
 *
 *  Copyright (c) 2022-2026, Bielefeld University
 *  Copyright (c) 2026, Neura Robotics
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
 *   * Neither the name of Bielefeld University nor Neura Robotics nor the names of their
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

// Verifies that urdf.source/srdf.source node parameters drive the Studio description-bundle load on the in-process
// ROS Simulation Server (StudioRosHarness): a file-sourced bundle ends in a running model. ROS 2 only, like the
// harness. Topic sources are covered by the Studio description-source tests.

#include <mujoco_nexus/ros/ros_version.hpp>

#if MJR_ROS_VERSION == ROS_2

#include <mujoco_nexus/middleware/middleware_core.hpp>
#include <mujoco_nexus/ros/studio/studio_ros_harness.hpp>

#include <gtest/gtest.h>
#include <mujoco/mujoco.h>
#include <rclcpp/rclcpp.hpp>

#include <cstdlib>
#include <string>

using mujoco_nexus::ros::studio::testing::StudioRosHarness;
using mujoco_nexus::ros::studio::testing::StudioRosHarnessOptions;

namespace {

std::string ResourcePath(const std::string &name)
{
	return std::string(TEST_RESOURCES_DIR) + "/" + name;
}

int CountFreeJointsOnBody(const mjModel *model, const std::string &body_name)
{
	const int body_id = mj_name2id(model, mjOBJ_BODY, body_name.c_str());
	if (body_id < 0)
		return 0;
	int count = 0;
	for (int joint_id = 0; joint_id < model->njnt; ++joint_id) {
		if (model->jnt_bodyid[joint_id] == body_id && model->jnt_type[joint_id] == mjJNT_FREE)
			++count;
	}
	return count;
}

class DescriptionBundleStudioTest : public ::testing::Test
{
protected:
	void SetUp() override { ASSERT_EQ(setenv("HOME", TEST_STUDIO_HOME, 1), 0); }

	void Set(const std::string &name, const std::string &value)
	{
		options_.param_overrides.emplace_back(name, rclcpp::ParameterValue(value));
	}
	void UrdfFile(const std::string &name)
	{
		Set("urdf.source", "file");
		Set("urdf.path", ResourcePath(name));
	}
	void SrdfFile(const std::string &name)
	{
		Set("srdf.source", "file");
		Set("srdf.path", ResourcePath(name));
	}
	void BaseMode(const std::string &mode) { Set("description.base_mode", mode); }

	// Starts the server (throws when the load fails) and runs `check` on the loaded model.
	template <typename Check>
	void StartAndCheck(Check check)
	{
		harness_.Start(options_);
		ASSERT_TRUE(harness_.ready());
		EXPECT_EQ(harness_.handle().core().OperationalStatus(), 0) << "server did not finish loading";
		bool ran = false;
		harness_.handle().WithBorrowedModel([&](const mjModel *model, const mjData *) {
			ran = true;
			check(model);
		});
		EXPECT_TRUE(ran);
	}

	StudioRosHarnessOptions options_;
	StudioRosHarness harness_;
};

} // namespace

TEST_F(DescriptionBundleStudioTest, FileSourcedBundleProducesARunningModel)
{
	UrdfFile("two_link_robot.urdf");
	SrdfFile("two_link_robot.srdf");
	BaseMode("fixed");
	StartAndCheck([](const mjModel *model) {
		ASSERT_NE(model, nullptr);
		// Empty modelfile + active bundle -> composed into the default world.
		EXPECT_NE(mj_name2id(model, mjOBJ_BODY, "base_link"), -1);
		EXPECT_NE(mj_name2id(model, mjOBJ_GEOM, "ground_plane"), -1);
	});
}

TEST_F(DescriptionBundleStudioTest, CustomSrdfTagsDoNotBreakNormalConversionWithoutHandlers)
{
	UrdfFile("two_link_robot.urdf");
	SrdfFile("srdf_extended_params_with_custom_tags.srdf");
	BaseMode("fixed");
	StartAndCheck([](const mjModel *model) {
		ASSERT_NE(model, nullptr);
		EXPECT_NE(mj_name2id(model, mjOBJ_BODY, "base_link"), -1);
	});
}

TEST_F(DescriptionBundleStudioTest, SrdfActuatorOverrideAppliesThroughRosParamBundle)
{
	UrdfFile("ros2_control_two_link_robot.urdf");
	SrdfFile("srdf_extended_params_actuator_override.srdf");
	Set("description.generate_actuators", "true");
	BaseMode("fixed");
	StartAndCheck([](const mjModel *model) {
		ASSERT_NE(model, nullptr);
		const int actuator = mj_name2id(model, mjOBJ_ACTUATOR, "joint_1_act_pos");
		ASSERT_NE(actuator, -1);
		EXPECT_DOUBLE_EQ(model->actuator_gainprm[mjNGAIN * actuator], 500.0);
	});
}

TEST_F(DescriptionBundleStudioTest, AbsentBundleParamsLeavesPlainModelfilePathWorking)
{
	// Absent description parameters must preserve the plain modelfile path.
	options_.modelfile = std::string(TEST_RESOURCES_DIR) + "/minimal_world.xml";
	StartAndCheck([](const mjModel *model) {
		ASSERT_NE(model, nullptr);
		EXPECT_EQ(mj_name2id(model, mjOBJ_BODY, "base_link"), -1);
	});
}

TEST_F(DescriptionBundleStudioTest, UrdfOnlyBundleUsesDefaultWorld)
{
	UrdfFile("two_link_robot.urdf");
	BaseMode("fixed");
	StartAndCheck([](const mjModel *model) {
		ASSERT_NE(model, nullptr);
		EXPECT_NE(mj_name2id(model, mjOBJ_BODY, "base_link"), -1);
		EXPECT_NE(mj_name2id(model, mjOBJ_GEOM, "ground_plane"), -1);
	});
}

TEST_F(DescriptionBundleStudioTest, BundleWithModelfileUsesThatFileAsWorld)
{
	UrdfFile("two_link_robot.urdf");
	options_.modelfile = std::string(TEST_RESOURCES_DIR) + "/minimal_world.xml";
	BaseMode("fixed");
	StartAndCheck([](const mjModel *model) {
		ASSERT_NE(model, nullptr);
		EXPECT_NE(mj_name2id(model, mjOBJ_BODY, "base_link"), -1);
		// minimal_world has no ground_plane -- absence proves we did not fall back to default_world
		EXPECT_EQ(mj_name2id(model, mjOBJ_GEOM, "ground_plane"), -1);
	});
}

TEST_F(DescriptionBundleStudioTest, AutoBaseModeThroughBundleAddsFreeJointForUnanchoredRoot)
{
	UrdfFile("unanchored_root_robot.urdf");
	BaseMode("auto");
	StartAndCheck([](const mjModel *model) {
		ASSERT_NE(model, nullptr);
		EXPECT_EQ(CountFreeJointsOnBody(model, "base_link"), 1);
	});
}

#else
#error "description_bundle_integration_test is ROS 2 only (StudioRosHarness)"
#endif
