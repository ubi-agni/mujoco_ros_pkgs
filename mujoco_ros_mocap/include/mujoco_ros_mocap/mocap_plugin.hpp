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

/* Authors: David P. Leins, Julian Leichert */

#pragma once

#include <mujoco_nexus/ros/ros_version.hpp>

#if MJR_ROS_VERSION == ROS_1
#include <ros/ros.h>

#include <mujoco_nexus/ros/ros_one/plugin_utils.hpp>
#include <mujoco_ros_msgs/MocapState.h>
#include <mujoco_ros_msgs/SetMocapState.h>
#else
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include <mujoco_nexus/ros/ros_two/plugin_utils.hpp>
#include <mujoco_ros_msgs/msg/mocap_state.hpp>
#include <mujoco_ros_msgs/srv/set_mocap_state.hpp>
#endif

#include <mujoco_nexus/ros/common_types.hpp>

#include <memory>

namespace mujoco_nexus::ros::mocap {

#if MJR_ROS_VERSION == ROS_1
using MocapState         = mujoco_ros_msgs::MocapState;
using MocapStateConstPtr = mujoco_ros_msgs::MocapState::ConstPtr;
using SetMocapState      = mujoco_ros_msgs::SetMocapState;
#else
using MocapState         = mujoco_ros_msgs::msg::MocapState;
using MocapStateConstPtr = mujoco_ros_msgs::msg::MocapState::ConstSharedPtr;
using SetMocapState      = mujoco_ros_msgs::srv::SetMocapState;
#endif

class MocapPlugin : public mujoco_nexus::ros::MujocoPlugin
{
public:
	~MocapPlugin() override = default;

	bool Load(const mjModel *m, mjData *d) override;
	void Reset() override;

	void ControlCallback(const mjModel *m, mjData *d) override;
	const MocapState &GetLastMocapState() const { return last_mocap_state_; }
	bool SetLastMocapState(const MocapState &state);
	MocapState GetCurrentMocapsAsMsg() const;

protected:
	void MocapStateCallback(const MocapStateConstPtr &msg);

#if MJR_ROS_VERSION == ROS_1
	bool MocapServiceCallback(SetMocapState::Request &req, SetMocapState::Response &resp);
#else
	void MocapServiceCallback(const std::shared_ptr<SetMocapState::Request> &req,
	                          const std::shared_ptr<SetMocapState::Response> &resp);
#endif

	const mjModel *m_{ nullptr };
	mjData *d_{ nullptr };

#if MJR_ROS_VERSION == ROS_1
	::ros::Subscriber pose_subscriber_;
	::ros::ServiceServer pose_service_;
#else
	rclcpp::Subscription<MocapState>::SharedPtr pose_subscriber_;
	rclcpp::Service<SetMocapState>::SharedPtr pose_service_;
#endif

	MocapState last_mocap_state_;
};

} // namespace mujoco_nexus::ros::mocap
