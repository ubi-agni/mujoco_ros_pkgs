#include <mujoco_nexus/ros/studio/description_source_resolve.hpp>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include <atomic>
#include <chrono>
#include <fstream>
#include <future>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>

namespace mujoco_nexus::ros::studio {

namespace {

std::string ReadFile(const std::string &path)
{
	std::ifstream in(path, std::ios::binary);
	if (!in) {
		throw std::runtime_error("Description source: failed to read file '" + path + "'");
	}
	std::ostringstream text;
	text << in.rdbuf();
	return text.str();
}

// transient_local + reliable matches a latched publisher: a volatile publisher that only sends after this
// subscription connects is never seen within the timeout, by design. No QoS profile receives both a pre-existing
// latched message and a live volatile stream, so the contract is fixed rather than dual-mode.
// The temp node is spun by its own executor, so it works whether or not the caller's node is already spinning.
std::string ReadTopic(const std::string &topic)
{
	static std::atomic<unsigned> counter{ 0 };
	auto node = std::make_shared<rclcpp::Node>("description_source_resolve_" + std::to_string(counter++));

	auto promise     = std::make_shared<std::promise<std::string>>();
	auto future      = promise->get_future();
	auto already_set = std::make_shared<std::atomic<bool>>(false);

	auto subscription = node->create_subscription<std_msgs::msg::String>(
	    topic, rclcpp::QoS(1).transient_local().reliable(),
	    [promise, already_set](const std_msgs::msg::String::SharedPtr msg) {
		    if (!already_set->exchange(true)) {
			    promise->set_value(msg->data);
		    }
	    });

	using namespace std::chrono_literals;
	switch (rclcpp::spin_until_future_complete(node, future, 5s)) {
		case rclcpp::FutureReturnCode::SUCCESS:
			return future.get();
		case rclcpp::FutureReturnCode::INTERRUPTED:
			throw std::runtime_error("Description source: interrupted while waiting for a message on topic '" + topic +
			                         "'");
		case rclcpp::FutureReturnCode::TIMEOUT:
			break;
	}
	throw std::runtime_error("Description source: timed out waiting for a message on topic '" + topic +
	                         "' (waited 5s). The publisher must publish std_msgs/String with transient_local + "
	                         "reliable QoS (a latched publisher).");
}

} // namespace

std::string ResolveDescriptionSourceToText(const DescriptionSource &source)
{
	if (source.kind == DescriptionSource::Kind::kFile) {
		return ReadFile(source.path);
	}
	return ReadTopic(source.topic);
}

} // namespace mujoco_nexus::ros::studio
