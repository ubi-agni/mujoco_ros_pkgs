#include <mujoco_nexus/dds/dds_time_publisher.hpp>

#include <mujoco_nexus_dds_msgs/CommonPubSubTypes.hpp>

#include <fastdds/dds/core/ReturnCode.hpp>
#include <fastdds/dds/domain/DomainParticipant.hpp>
#include <fastdds/dds/publisher/DataWriter.hpp>
#include <fastdds/dds/publisher/Publisher.hpp>
#include <fastdds/dds/publisher/qos/DataWriterQos.hpp>
#include <fastdds/dds/publisher/qos/PublisherQos.hpp>
#include <fastdds/dds/topic/Topic.hpp>
#include <fastdds/dds/topic/TypeSupport.hpp>

#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>

namespace mujoco_nexus::dds {

namespace fdds = eprosima::fastdds::dds;

struct DdsTimePublisher::Impl
{
	fdds::DomainParticipant &participant;
	fdds::Topic *topic         = nullptr;
	fdds::Publisher *publisher = nullptr;
	fdds::DataWriter *writer   = nullptr;

	explicit Impl(fdds::DomainParticipant &owner) : participant(owner) {}

	~Impl()
	{
		if (writer != nullptr) {
			publisher->delete_datawriter(writer);
		}
		if (publisher != nullptr) {
			participant.delete_publisher(publisher);
		}
		if (topic != nullptr) {
			participant.delete_topic(topic);
		}
	}
};

DdsTimePublisher::DdsTimePublisher(fdds::DomainParticipant &participant, const std::string &topic_namespace)
    : impl_(std::make_unique<Impl>(participant))
{
	fdds::TypeSupport type(new SimTimePubSubType());
	const std::string name = topic_namespace + "clock";
	if (type.register_type(&participant) == fdds::RETCODE_OK) {
		impl_->topic     = participant.create_topic(name, type.get_type_name(), fdds::TOPIC_QOS_DEFAULT);
		impl_->publisher = participant.create_publisher(fdds::PUBLISHER_QOS_DEFAULT);
	}
	if (impl_->topic != nullptr && impl_->publisher != nullptr) {
		fdds::DataWriterQos qos = fdds::DATAWRITER_QOS_DEFAULT;
		qos.reliability().kind  = fdds::BEST_EFFORT_RELIABILITY_QOS;
		qos.durability().kind   = fdds::VOLATILE_DURABILITY_QOS;
		qos.history().kind      = fdds::KEEP_LAST_HISTORY_QOS;
		qos.history().depth     = 1;
		impl_->writer           = impl_->publisher->create_datawriter(impl_->topic, qos);
	}
	if (impl_->writer == nullptr) {
		throw std::runtime_error("cannot create the DDS sim time writer on " + name);
	}
}

DdsTimePublisher::~DdsTimePublisher() = default;

void DdsTimePublisher::PublishSimTime(mjtNum sim_time)
{
	if (!std::isfinite(sim_time) || sim_time < 0) {
		return;
	}
	const double seconds = std::floor(sim_time);
	if (seconds > static_cast<double>(std::numeric_limits<std::int32_t>::max())) {
		return;
	}
	auto nanoseconds = static_cast<std::uint32_t>(std::llround((sim_time - seconds) * 1e9));
	auto whole       = static_cast<std::int32_t>(seconds);
	if (nanoseconds >= 1000000000u) {
		nanoseconds -= 1000000000u;
		++whole;
	}
	SimTime stamp;
	stamp.sec(whole);
	stamp.nanosec(nanoseconds);
	impl_->writer->write(&stamp);
}

} // namespace mujoco_nexus::dds
