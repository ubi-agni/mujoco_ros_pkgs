#pragma once

// A minimal FastDDS request/reply client for the adapter tests: one request writer and one reply reader per service,
// replies matched by the request header.

#include <fastdds/dds/core/ReturnCode.hpp>
#include <fastdds/dds/domain/DomainParticipant.hpp>
#include <fastdds/dds/publisher/DataWriter.hpp>
#include <fastdds/dds/publisher/Publisher.hpp>
#include <fastdds/dds/subscriber/DataReader.hpp>
#include <fastdds/dds/subscriber/SampleInfo.hpp>
#include <fastdds/dds/subscriber/Subscriber.hpp>
#include <fastdds/dds/topic/Topic.hpp>
#include <fastdds/dds/topic/TypeSupport.hpp>

#include <array>
#include <chrono>
#include <cstdint>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <thread>

namespace mujoco_nexus::dds::testing {

template <class RequestPubSubType, class ReplyPubSubType>
class RpcTestClient
{
public:
	using Request = typename RequestPubSubType::type;
	using Reply   = typename ReplyPubSubType::type;

	RpcTestClient(eprosima::fastdds::dds::DomainParticipant &participant, const std::string &service_topic)
	    : participant_(participant)
	{
		namespace fdds = eprosima::fastdds::dds;
		std::random_device random;
		for (auto &byte : requester_id_) {
			byte = static_cast<std::uint8_t>(random());
		}
		fdds::TypeSupport request_type(new RequestPubSubType());
		fdds::TypeSupport reply_type(new ReplyPubSubType());
		request_type.register_type(&participant_);
		reply_type.register_type(&participant_);
		request_topic_ =
		    participant_.create_topic(service_topic + "/Request", request_type.get_type_name(), fdds::TOPIC_QOS_DEFAULT);
		reply_topic_ =
		    participant_.create_topic(service_topic + "/Reply", reply_type.get_type_name(), fdds::TOPIC_QOS_DEFAULT);
		publisher_  = participant_.create_publisher(fdds::PUBLISHER_QOS_DEFAULT);
		subscriber_ = participant_.create_subscriber(fdds::SUBSCRIBER_QOS_DEFAULT);
		if (request_topic_ == nullptr || reply_topic_ == nullptr || publisher_ == nullptr || subscriber_ == nullptr) {
			throw std::runtime_error("cannot create the client entities of " + service_topic);
		}
		fdds::DataWriterQos writer_qos = fdds::DATAWRITER_QOS_DEFAULT;
		writer_qos.reliability().kind  = fdds::RELIABLE_RELIABILITY_QOS;
		writer_qos.durability().kind   = fdds::VOLATILE_DURABILITY_QOS;
		writer_qos.history().kind      = fdds::KEEP_LAST_HISTORY_QOS;
		writer_qos.history().depth     = 10;
		fdds::DataReaderQos reader_qos = fdds::DATAREADER_QOS_DEFAULT;
		reader_qos.reliability().kind  = fdds::RELIABLE_RELIABILITY_QOS;
		reader_qos.durability().kind   = fdds::VOLATILE_DURABILITY_QOS;
		reader_qos.history().kind      = fdds::KEEP_LAST_HISTORY_QOS;
		reader_qos.history().depth     = 10;
		writer_                        = publisher_->create_datawriter(request_topic_, writer_qos);
		reader_                        = subscriber_->create_datareader(reply_topic_, reader_qos);
		if (writer_ == nullptr || reader_ == nullptr) {
			throw std::runtime_error("cannot create the client reader or writer of " + service_topic);
		}
	}

	~RpcTestClient()
	{
		publisher_->delete_datawriter(writer_);
		subscriber_->delete_datareader(reader_);
		participant_.delete_publisher(publisher_);
		participant_.delete_subscriber(subscriber_);
		participant_.delete_topic(request_topic_);
		participant_.delete_topic(reply_topic_);
	}

	RpcTestClient(const RpcTestClient &)            = delete;
	RpcTestClient &operator=(const RpcTestClient &) = delete;

	/// True once the server's request reader and reply writer are both matched.
	bool WaitForServer(std::chrono::milliseconds timeout)
	{
		const auto deadline = std::chrono::steady_clock::now() + timeout;
		while (std::chrono::steady_clock::now() < deadline) {
			eprosima::fastdds::dds::PublicationMatchedStatus publication;
			eprosima::fastdds::dds::SubscriptionMatchedStatus subscription;
			writer_->get_publication_matched_status(publication);
			reader_->get_subscription_matched_status(subscription);
			if (publication.current_count > 0 && subscription.current_count > 0) {
				return true;
			}
			std::this_thread::sleep_for(std::chrono::milliseconds(20));
		}
		return false;
	}

	/// Sends `request` with a fresh header and waits for its reply. nullopt when none came in time.
	std::optional<Reply> Call(Request request, std::chrono::milliseconds timeout)
	{
		namespace fdds = eprosima::fastdds::dds;
		request.header().requester_id(requester_id_);
		request.header().sequence_number(++sequence_);
		if (writer_->write(&request) != fdds::RETCODE_OK) {
			return std::nullopt;
		}
		const auto deadline = std::chrono::steady_clock::now() + timeout;
		while (std::chrono::steady_clock::now() < deadline) {
			Reply reply;
			fdds::SampleInfo info;
			while (reader_->take_next_sample(&reply, &info) == fdds::RETCODE_OK) {
				if (info.valid_data && reply.header().requester_id() == requester_id_ &&
				    reply.header().sequence_number() == sequence_) {
					return reply;
				}
			}
			reader_->wait_for_unread_message(fdds::Duration_t(0, 50000000));
		}
		return std::nullopt;
	}

	const std::array<std::uint8_t, 16> &requester_id() const { return requester_id_; }
	std::uint64_t last_sequence_number() const { return sequence_; }

private:
	eprosima::fastdds::dds::DomainParticipant &participant_;
	eprosima::fastdds::dds::Topic *request_topic_   = nullptr;
	eprosima::fastdds::dds::Topic *reply_topic_     = nullptr;
	eprosima::fastdds::dds::Publisher *publisher_   = nullptr;
	eprosima::fastdds::dds::Subscriber *subscriber_ = nullptr;
	eprosima::fastdds::dds::DataWriter *writer_     = nullptr;
	eprosima::fastdds::dds::DataReader *reader_     = nullptr;
	std::array<std::uint8_t, 16> requester_id_{};
	std::uint64_t sequence_ = 0;
};

/// A plain topic reader (the step feedback): RELIABLE, VOLATILE, KEEP_LAST(32).
template <class PubSubType>
class TopicTestReader
{
public:
	using Sample = typename PubSubType::type;

	TopicTestReader(eprosima::fastdds::dds::DomainParticipant &participant, const std::string &topic_name)
	    : participant_(participant)
	{
		namespace fdds = eprosima::fastdds::dds;
		fdds::TypeSupport type(new PubSubType());
		type.register_type(&participant_);
		topic_      = participant_.create_topic(topic_name, type.get_type_name(), fdds::TOPIC_QOS_DEFAULT);
		subscriber_ = participant_.create_subscriber(fdds::SUBSCRIBER_QOS_DEFAULT);
		if (topic_ == nullptr || subscriber_ == nullptr) {
			throw std::runtime_error("cannot create the reader entities of " + topic_name);
		}
		fdds::DataReaderQos qos = fdds::DATAREADER_QOS_DEFAULT;
		qos.reliability().kind  = fdds::RELIABLE_RELIABILITY_QOS;
		qos.durability().kind   = fdds::VOLATILE_DURABILITY_QOS;
		qos.history().kind      = fdds::KEEP_LAST_HISTORY_QOS;
		qos.history().depth     = 32;
		reader_                 = subscriber_->create_datareader(topic_, qos);
		if (reader_ == nullptr) {
			throw std::runtime_error("cannot create the reader of " + topic_name);
		}
	}

	~TopicTestReader()
	{
		subscriber_->delete_datareader(reader_);
		participant_.delete_subscriber(subscriber_);
		participant_.delete_topic(topic_);
	}

	TopicTestReader(const TopicTestReader &)            = delete;
	TopicTestReader &operator=(const TopicTestReader &) = delete;

	bool WaitForWriter(std::chrono::milliseconds timeout)
	{
		const auto deadline = std::chrono::steady_clock::now() + timeout;
		while (std::chrono::steady_clock::now() < deadline) {
			eprosima::fastdds::dds::SubscriptionMatchedStatus status;
			reader_->get_subscription_matched_status(status);
			if (status.current_count > 0) {
				return true;
			}
			std::this_thread::sleep_for(std::chrono::milliseconds(20));
		}
		return false;
	}

	/// The first sample taken from now on for which `accept` holds. nullopt when none came in time.
	template <class Predicate>
	std::optional<Sample> WaitFor(Predicate accept, std::chrono::milliseconds timeout)
	{
		namespace fdds      = eprosima::fastdds::dds;
		const auto deadline = std::chrono::steady_clock::now() + timeout;
		while (std::chrono::steady_clock::now() < deadline) {
			Sample sample;
			fdds::SampleInfo info;
			while (reader_->take_next_sample(&sample, &info) == fdds::RETCODE_OK) {
				if (info.valid_data && accept(sample)) {
					return sample;
				}
			}
			reader_->wait_for_unread_message(fdds::Duration_t(0, 50000000));
		}
		return std::nullopt;
	}

private:
	eprosima::fastdds::dds::DomainParticipant &participant_;
	eprosima::fastdds::dds::Topic *topic_           = nullptr;
	eprosima::fastdds::dds::Subscriber *subscriber_ = nullptr;
	eprosima::fastdds::dds::DataReader *reader_     = nullptr;
};

} // namespace mujoco_nexus::dds::testing
