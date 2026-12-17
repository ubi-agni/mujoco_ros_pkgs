// A Control API client on plain FastDDS 3 and the generated types only: no ROS and no mujoco_nexus. It reads the sim
// info of a running mujoco_nexus_dds_server the way any other program on the network would.

#include <mujoco_nexus_dds_msgs/ControlPubSubTypes.hpp>

#include <fastdds/dds/core/ReturnCode.hpp>
#include <fastdds/dds/domain/DomainParticipant.hpp>
#include <fastdds/dds/domain/DomainParticipantFactory.hpp>
#include <fastdds/dds/publisher/DataWriter.hpp>
#include <fastdds/dds/publisher/Publisher.hpp>
#include <fastdds/dds/publisher/qos/DataWriterQos.hpp>
#include <fastdds/dds/subscriber/DataReader.hpp>
#include <fastdds/dds/subscriber/SampleInfo.hpp>
#include <fastdds/dds/subscriber/Subscriber.hpp>
#include <fastdds/dds/subscriber/qos/DataReaderQos.hpp>
#include <fastdds/dds/topic/ContentFilteredTopic.hpp>
#include <fastdds/dds/topic/Topic.hpp>
#include <fastdds/dds/topic/TypeSupport.hpp>

#include <array>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace {

namespace fdds = eprosima::fastdds::dds;
using namespace mujoco_nexus::dds;

constexpr char kLogPrefix[] = "[mujoco_nexus_dds_client]";

struct Options
{
	int domain_id = 0;
	std::string topic_namespace;
	std::string sim_name = "mujoco_server";
	double timeout_s     = 2.0;
	std::string command;
};

void PrintUsage(const char *program)
{
	std::fprintf(stderr,
	             "usage: %s [--domain_id=N] [--sim_name=NAME | --namespace=NS] [--timeout_s=S] get_sim_info\n"
	             "  Reads the sim info of a mujoco_nexus_dds_server. The namespace defaults to mujoco/<sim_name>/.\n"
	             "  Exit status: 0 replied, 1 no server or no reply within the timeout, 2 usage.\n",
	             program);
}

bool ParseArgs(int argc, char **argv, Options &options)
{
	try {
		for (int i = 1; i < argc; ++i) {
			const std::string arg = argv[i];
			const auto value      = [&](const std::string &flag) -> std::optional<std::string> {
            if (arg.rfind(flag + "=", 0) == 0) {
               return arg.substr(flag.size() + 1);
            }
            return std::nullopt;
			};
			if (const auto v = value("--domain_id")) {
				options.domain_id = std::stoi(*v);
			} else if (const auto v = value("--sim_name")) {
				options.sim_name = *v;
			} else if (const auto v = value("--namespace")) {
				options.topic_namespace = *v;
			} else if (const auto v = value("--timeout_s")) {
				options.timeout_s = std::stod(*v);
			} else if (arg.rfind("--", 0) != 0 && options.command.empty()) {
				options.command = arg;
			} else {
				return false;
			}
		}
	} catch (const std::exception &) {
		return false;
	}
	if (options.topic_namespace.empty()) {
		options.topic_namespace = "mujoco/" + options.sim_name + "/";
	} else if (options.topic_namespace.back() != '/') {
		options.topic_namespace += '/';
	}
	return options.command == "get_sim_info" && options.domain_id >= 0 && options.domain_id <= 232 &&
	       options.timeout_s > 0;
}

std::array<std::uint8_t, 16> RandomRequesterId()
{
	std::random_device random;
	std::array<std::uint8_t, 16> id{};
	for (auto &byte : id) {
		byte = static_cast<std::uint8_t>(random());
	}
	return id;
}

// One service call: a request writer, and a reply reader that takes only this client's replies.
template <class RequestType, class ReplyType>
class Client
{
public:
	using Request = typename RequestType::type;
	using Reply   = typename ReplyType::type;

	Client(fdds::DomainParticipant &participant, const std::string &service_topic)
	    : participant_(participant), requester_id_(RandomRequesterId())
	{
		fdds::TypeSupport request_type(new RequestType());
		fdds::TypeSupport reply_type(new ReplyType());
		if (request_type.register_type(&participant_) != fdds::RETCODE_OK ||
		    reply_type.register_type(&participant_) != fdds::RETCODE_OK) {
			throw std::runtime_error("cannot register the types of " + service_topic);
		}
		request_topic_ =
		    participant_.create_topic(service_topic + "/Request", request_type.get_type_name(), fdds::TOPIC_QOS_DEFAULT);
		reply_topic_ =
		    participant_.create_topic(service_topic + "/Reply", reply_type.get_type_name(), fdds::TOPIC_QOS_DEFAULT);
		publisher_  = participant_.create_publisher(fdds::PUBLISHER_QOS_DEFAULT);
		subscriber_ = participant_.create_subscriber(fdds::SUBSCRIBER_QOS_DEFAULT);
		if (request_topic_ == nullptr || reply_topic_ == nullptr || publisher_ == nullptr || subscriber_ == nullptr) {
			throw std::runtime_error("cannot create the entities of " + service_topic);
		}
		// The reply topic carries every client's replies: the filter asks the server to send only this client's.
		std::string expression;
		std::vector<std::string> parameters;
		for (std::size_t i = 0; i < requester_id_.size(); ++i) {
			expression += (i == 0 ? "" : " AND ") + std::string("header.requester_id[") + std::to_string(i) + "] = %" +
			              std::to_string(i);
			parameters.push_back(std::to_string(requester_id_[i]));
		}
		filtered_reply_topic_ = participant_.create_contentfilteredtopic(service_topic + "/Reply/" + Hex(requester_id_),
		                                                                 reply_topic_, expression, parameters);
		if (filtered_reply_topic_ == nullptr) {
			throw std::runtime_error("cannot filter the replies of " + service_topic);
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
		reader_                        = subscriber_->create_datareader(filtered_reply_topic_, reader_qos);
		if (writer_ == nullptr || reader_ == nullptr) {
			throw std::runtime_error("cannot create the reader or writer of " + service_topic);
		}
	}

	~Client()
	{
		publisher_->delete_datawriter(writer_);
		subscriber_->delete_datareader(reader_);
		participant_.delete_publisher(publisher_);
		participant_.delete_subscriber(subscriber_);
		participant_.delete_contentfilteredtopic(filtered_reply_topic_);
		participant_.delete_topic(request_topic_);
		participant_.delete_topic(reply_topic_);
	}
	Client(const Client &)            = delete;
	Client &operator=(const Client &) = delete;

	/// True once the server's request reader and reply writer are both matched.
	bool WaitForServer(std::chrono::steady_clock::time_point deadline)
	{
		while (std::chrono::steady_clock::now() < deadline) {
			fdds::PublicationMatchedStatus publication;
			fdds::SubscriptionMatchedStatus subscription;
			writer_->get_publication_matched_status(publication);
			reader_->get_subscription_matched_status(subscription);
			if (publication.current_count > 0 && subscription.current_count > 0) {
				return true;
			}
			std::this_thread::sleep_for(std::chrono::milliseconds(20));
		}
		return false;
	}

	/// The reply to `request`, sent with a fresh header. nullopt when none came by `deadline`.
	std::optional<Reply> Call(Request request, std::chrono::steady_clock::time_point deadline)
	{
		request.header().requester_id(requester_id_);
		request.header().sequence_number(++sequence_);
		if (writer_->write(&request) != fdds::RETCODE_OK) {
			return std::nullopt;
		}
		while (std::chrono::steady_clock::now() < deadline) {
			Reply reply;
			fdds::SampleInfo info;
			while (reader_->take_next_sample(&reply, &info) == fdds::RETCODE_OK) {
				// The filter is only a bandwidth saving: a writer that ignores it still delivers other clients' replies.
				if (info.valid_data && reply.header().requester_id() == requester_id_ &&
				    reply.header().sequence_number() == sequence_) {
					return reply;
				}
			}
			reader_->wait_for_unread_message(fdds::Duration_t(0, 50000000));
		}
		return std::nullopt;
	}

private:
	static std::string Hex(const std::array<std::uint8_t, 16> &id)
	{
		static constexpr char kDigits[] = "0123456789abcdef";
		std::string out;
		for (const auto byte : id) {
			out += kDigits[byte >> 4];
			out += kDigits[byte & 0xf];
		}
		return out;
	}

	fdds::DomainParticipant &participant_;
	std::array<std::uint8_t, 16> requester_id_;
	std::uint64_t sequence_                           = 0;
	fdds::Topic *request_topic_                       = nullptr;
	fdds::Topic *reply_topic_                         = nullptr;
	fdds::ContentFilteredTopic *filtered_reply_topic_ = nullptr;
	fdds::Publisher *publisher_                       = nullptr;
	fdds::Subscriber *subscriber_                     = nullptr;
	fdds::DataWriter *writer_                         = nullptr;
	fdds::DataReader *reader_                         = nullptr;
};

const char *Bool(bool value)
{
	return value ? "true" : "false";
}

int GetSimInfo(fdds::DomainParticipant &participant, const Options &options)
{
	const std::string service = options.topic_namespace + "get_sim_info";
	const auto deadline       = std::chrono::steady_clock::now() + std::chrono::duration_cast<std::chrono::milliseconds>(
                                                                std::chrono::duration<double>(options.timeout_s));
	Client<GetSimInfoRequestPubSubType, GetSimInfoReplyPubSubType> client(participant, service);
	if (!client.WaitForServer(deadline)) {
		std::fprintf(stderr, "%s no server for %s on domain %d within %g s\n", kLogPrefix, service.c_str(),
		             options.domain_id, options.timeout_s);
		return 1;
	}
	const auto reply = client.Call(GetSimInfoRequest(), deadline);
	if (!reply.has_value()) {
		// A query is safe to send again. A mutating request is not: re-query the state instead of repeating it.
		std::fprintf(stderr, "%s no reply from %s within %g s\n", kLogPrefix, service.c_str(), options.timeout_s);
		return 1;
	}
	const auto &state = reply->state();
	std::printf("model_path: %s\n", state.model_path().c_str());
	std::printf("model_valid: %s\n", Bool(state.model_valid()));
	std::printf("load_count: %u\n", static_cast<unsigned>(state.load_count()));
	std::printf("loading_state: %u %s\n", static_cast<unsigned>(state.loading_state().value()),
	            state.loading_state().description().c_str());
	std::printf("paused: %s\n", Bool(state.paused()));
	std::printf("pending_sim_steps: %u\n", static_cast<unsigned>(state.pending_sim_steps()));
	std::printf("rt_measured: %g\n", static_cast<double>(state.rt_measured()));
	std::printf("rt_setting: %g\n", static_cast<double>(state.rt_setting()));
	return 0;
}

} // namespace

int main(int argc, char **argv)
{
	Options options;
	if (!ParseArgs(argc, argv, options)) {
		PrintUsage(argv[0]);
		return 2;
	}
	auto *factory     = fdds::DomainParticipantFactory::get_instance();
	auto *participant = factory->create_participant(options.domain_id, fdds::PARTICIPANT_QOS_DEFAULT);
	if (participant == nullptr) {
		std::fprintf(stderr, "%s cannot create a DDS participant on domain %d\n", kLogPrefix, options.domain_id);
		return 1;
	}
	int rc = 1;
	try {
		rc = GetSimInfo(*participant, options);
	} catch (const std::exception &e) {
		std::fprintf(stderr, "%s %s\n", kLogPrefix, e.what());
	}
	participant->delete_contained_entities();
	factory->delete_participant(participant);
	return rc;
}
