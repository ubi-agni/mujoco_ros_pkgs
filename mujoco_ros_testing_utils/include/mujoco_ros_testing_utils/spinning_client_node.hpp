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

#include <rclcpp/rclcpp.hpp>

#include <atomic>
#include <chrono>
#include <memory>
#include <string>
#include <thread>

namespace testing {

/// A client node that spins on its own thread, as a downstream node would, so subscriptions deliver while the test
/// thread steps the server. A stop flag instead of executor.cancel(): cancel() before spin() has started is lost and
/// the join would hang.
class SpinningClientNode
{
public:
	explicit SpinningClientNode(const std::string &name) : node_(std::make_shared<rclcpp::Node>(name))
	{
		executor_.add_node(node_);
		spin_ = std::thread([this] {
			while (!stop_.load()) {
				executor_.spin_once(std::chrono::milliseconds(10));
			}
		});
	}
	~SpinningClientNode()
	{
		stop_.store(true);
		spin_.join();
	}
	SpinningClientNode(const SpinningClientNode &)            = delete;
	SpinningClientNode &operator=(const SpinningClientNode &) = delete;

	rclcpp::Node *get() { return node_.get(); }

private:
	rclcpp::Node::SharedPtr node_;
	rclcpp::executors::SingleThreadedExecutor executor_;
	std::atomic<bool> stop_{ false };
	std::thread spin_;
};

} // namespace testing
