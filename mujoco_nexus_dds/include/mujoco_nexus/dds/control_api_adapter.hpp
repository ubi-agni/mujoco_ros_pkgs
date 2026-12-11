#pragma once

#include <mujoco_nexus/model_edit_batch.hpp>

#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace eprosima::fastdds::dds {
class DomainParticipant;
} // namespace eprosima::fastdds::dds

namespace mujoco_nexus::middleware {
class MiddlewareCore;
} // namespace mujoco_nexus::middleware

namespace mujoco_nexus::dds {

/// "mujoco/<sim_name>/": the prefix of every topic a server with that name serves.
std::string DefaultTopicNamespace(const std::string &sim_name);

struct ControlApiAdapterOptions
{
	/// Prefix of every topic, ending in '/'.
	std::string topic_namespace = DefaultTopicNamespace("mujoco_server");
	/// Read on every load_initial_joint_states request, so the latest configuration applies. Unset loads none.
	std::function<InitialJointStates()> read_initial_joint_states;
};

/**
 * The Control API services over FastDDS request/reply topics: `<namespace><service>/Request` and `.../Reply`.
 * Each request is answered through the flavor-neutral Handle* body the ROS services use, behind the same RosApiGate,
 * and every received request gets a reply with its RequestHeader copied in. Requests are served one at a time on a
 * thread of the adapter's own, never on a FastDDS listener thread.
 *
 * Shutdown and Reset take the admin hash of the request, unlike the ROS Empty services.
 * Not served here: sensors, cameras, pluginlib, mocap, the step action and attach/detach.
 */
class ControlApiAdapter
{
public:
	/// Creates the topics, readers and writers on `participant` and starts serving. Both must outlive the adapter.
	/// Throws std::runtime_error when an entity cannot be created.
	ControlApiAdapter(eprosima::fastdds::dds::DomainParticipant &participant, middleware::MiddlewareCore &core,
	                  ControlApiAdapterOptions options);
	/// Stops serving and deletes the adapter's entities. Drain first while the Core may be going away.
	~ControlApiAdapter();
	ControlApiAdapter(const ControlApiAdapter &)            = delete;
	ControlApiAdapter &operator=(const ControlApiAdapter &) = delete;

	/// See RosApiGate::Close: later requests are answered as refused without touching the Core. False when a request
	/// was still running on the Core after `timeout`.
	bool Drain(std::chrono::milliseconds timeout);
	/// The served service names, in the topic form (`set_pause`, ...).
	std::vector<std::string> ServiceNames() const;

private:
	struct Impl;
	std::unique_ptr<Impl> impl_;
};

} // namespace mujoco_nexus::dds
