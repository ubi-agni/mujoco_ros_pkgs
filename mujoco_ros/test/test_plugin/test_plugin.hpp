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

#pragma once

#include <mujoco_nexus/ros/ros_version.hpp>

#if MJR_ROS_VERSION == ROS_1
#include <mujoco_nexus/ros/ros_one/plugin_utils.hpp>
#include <rosgraph_msgs/Clock.h>
#else // MJR_ROS_VERSION == ROS_2
#include <mujoco_nexus/ros/ros_two/plugin_utils.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#endif
#include <mujoco_nexus/ros/common_types.hpp>
#include <mujoco_nexus/ros/server_context.hpp>

#include <atomic>
#include <cstdint>
#include <memory>

using namespace mujoco_nexus;
using namespace mujoco_nexus::ros;
namespace mujoco_nexus::ros {
class TestPlugin : public MujocoPlugin
{
public:
	TestPlugin() = default;
	~TestPlugin() override;
	bool Load(const mjModel *m, mjData *d) override;
	void Reset() override;
	void ControlCallback(const mjModel *model, mjData *data) override;
	void PassiveCallback(const mjModel *model, mjData *data) override;
	void RenderCallback(const mjModel *model, mjData *data, mjvScene *scene) override;
	void LastStageCallback(const mjModel *model, mjData *data) override;
	void OnGeomChanged(const mjModel *model, mjData *data, const int geom_id) override;

	// Valid for the plugin's own generation only.
	const mjModel *m_;
	mjData *d_;

	std::atomic_int ran_reset              = { false };
	std::atomic_int ran_control_cb         = { false };
	std::atomic_int ran_passive_cb         = { false };
	std::atomic_int ran_render_cb          = { false };
	std::atomic_int ran_last_cb            = { false };
	std::atomic_int ran_on_geom_changed_cb = { false };
	std::atomic_int got_config_param       = { false };
	std::atomic_int got_lvl1_nested_array  = { false };
	std::atomic_int got_lvl1_nested_struct = { false };
	std::atomic_int got_lvl2_nested_array  = { false };
	std::atomic_int got_lvl2_nested_struct = { false };
	std::atomic_int should_fail            = { false };

	std::unique_ptr<OffscreenCameraHandle> offscreen_camera_;
	std::atomic_bool offscreen_open_failed{ false };
	std::atomic_bool saw_lease{ false };
	std::atomic_uint64_t capture_id{ 0 };
	std::atomic_int64_t simulation_time_ns{ 0 };

	// With the `report_control` plugin parameter, the first Control callback publishes its sim time on the latched
	// `<server>/test_plugin/control_ran`, so out-of-process tests can see that the host dispatched Control.
#if MJR_ROS_VERSION == ROS_1
	::ros::Publisher control_ran_pub_;
#else
	rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr control_ran_pub_;
#endif
	std::atomic_bool reported_control_{ false };

	static std::atomic_int load_count;
	static std::atomic_int destruction_count;
};
} // namespace mujoco_nexus::ros
