#include <mujoco_nexus/ros/studio/description_source_resolve.hpp>

#include <ros/callback_queue.h>
#include <ros/ros.h>
#include <std_msgs/String.h>

#include <boost/function.hpp>

#include <fstream>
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

// A latched publisher (latch=true) is required: a non-latched one that only sends after this subscriber connects is
// never seen within the timeout, by design. The private queue is drained here, so the wait does not depend on a
// spinner of the caller's.
std::string ReadTopic(const std::string &topic)
{
	::ros::CallbackQueue queue;
	::ros::NodeHandle nh;
	nh.setCallbackQueue(&queue);

	std::string content;
	bool received = false;
	::ros::Subscriber sub =
	    nh.subscribe<std_msgs::String>(topic, 1,
	                                   boost::function<void(const std_msgs::String::ConstPtr &)>(
	                                       [&content, &received](const std_msgs::String::ConstPtr &msg) {
		                                       if (!received) {
			                                       content  = msg->data;
			                                       received = true;
		                                       }
	                                       }));

	const ::ros::WallTime deadline = ::ros::WallTime::now() + ::ros::WallDuration(5.0);
	while (!received && ::ros::ok() && ::ros::WallTime::now() < deadline) {
		queue.callAvailable(::ros::WallDuration(0.05));
	}
	if (received) {
		return content;
	}
	if (!::ros::ok()) {
		throw std::runtime_error("Description source: interrupted while waiting for a message on topic '" + topic + "'");
	}
	throw std::runtime_error("Description source: timed out waiting for a message on topic '" + topic +
	                         "' (waited 5s). The publisher must latch (publish with latch=true).");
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
