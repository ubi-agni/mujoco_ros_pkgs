#pragma once

#include <mujoco_nexus/middleware/i_time_publisher.hpp>

#include <memory>
#include <string>

namespace eprosima::fastdds::dds {
class DomainParticipant;
} // namespace eprosima::fastdds::dds

namespace mujoco_nexus::dds {

/// Publishes sim time as SimTime on `<namespace>clock`: best effort, latest wins (KEEP_LAST 1), so a slow reader never
/// holds up the physics thread that publishes.
class DdsTimePublisher final : public middleware::ITimePublisher
{
public:
	/// `participant` must outlive the publisher. Throws std::runtime_error when an entity cannot be created.
	DdsTimePublisher(eprosima::fastdds::dds::DomainParticipant &participant, const std::string &topic_namespace);
	~DdsTimePublisher() override;
	DdsTimePublisher(const DdsTimePublisher &)            = delete;
	DdsTimePublisher &operator=(const DdsTimePublisher &) = delete;

	void PublishSimTime(mjtNum sim_time) override;

private:
	struct Impl;
	std::unique_ptr<Impl> impl_;
};

} // namespace mujoco_nexus::dds
