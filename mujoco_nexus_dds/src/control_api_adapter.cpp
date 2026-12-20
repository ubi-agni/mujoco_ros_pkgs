#include <mujoco_nexus/dds/control_api_adapter.hpp>

#include <mujoco_nexus/core_log.hpp>
#include <mujoco_nexus/middleware/middleware_core.hpp>
#include <mujoco_nexus/runtime_options.hpp>
#include <mujoco_nexus/studio/attach_detach_service.hpp>
#include <mujoco_nexus/studio/control_api_service.hpp>

#include <mujoco_nexus_dds_msgs/ControlPubSubTypes.hpp>
#include <mujoco_nexus_dds_msgs/RuntimeOptionsPubSubTypes.hpp>
#include <mujoco_nexus_dds_msgs/StepPubSubTypes.hpp>

#include <fastdds/dds/core/ReturnCode.hpp>
#include <fastdds/dds/core/condition/GuardCondition.hpp>
#include <fastdds/dds/core/condition/WaitSet.hpp>
#include <fastdds/dds/domain/DomainParticipant.hpp>
#include <fastdds/dds/publisher/DataWriter.hpp>
#include <fastdds/dds/publisher/Publisher.hpp>
#include <fastdds/dds/publisher/qos/DataWriterQos.hpp>
#include <fastdds/dds/publisher/qos/PublisherQos.hpp>
#include <fastdds/dds/subscriber/DataReader.hpp>
#include <fastdds/dds/subscriber/ReadCondition.hpp>
#include <fastdds/dds/subscriber/SampleInfo.hpp>
#include <fastdds/dds/subscriber/Subscriber.hpp>
#include <fastdds/dds/subscriber/qos/DataReaderQos.hpp>
#include <fastdds/dds/subscriber/qos/SubscriberQos.hpp>
#include <fastdds/dds/topic/Topic.hpp>
#include <fastdds/dds/topic/TypeSupport.hpp>

#include <array>
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <exception>
#include <functional>
#include <list>
#include <locale>
#include <mutex>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <type_traits>
#include <unordered_map>
#include <utility>
#include <vector>

namespace mujoco_nexus::dds {

namespace fdds = eprosima::fastdds::dds;

using middleware::MiddlewareCore;
using studio::ServiceOutcome;

std::string DefaultTopicNamespace(const std::string &sim_name)
{
	return "mujoco/" + sim_name + "/";
}

namespace {

// The process-wide part of the topic and the entities every service creates its reader and writer in.
struct Entities
{
	fdds::DomainParticipant &participant;
	fdds::Publisher &publisher;
	fdds::Subscriber &subscriber;
	std::string topic_namespace;
};

fdds::DataReaderQos RequestReaderQos()
{
	fdds::DataReaderQos qos = fdds::DATAREADER_QOS_DEFAULT;
	qos.reliability().kind  = fdds::RELIABLE_RELIABILITY_QOS;
	qos.durability().kind   = fdds::VOLATILE_DURABILITY_QOS;
	qos.history().kind      = fdds::KEEP_LAST_HISTORY_QOS;
	qos.history().depth     = 10;
	return qos;
}

fdds::DataWriterQos ReplyWriterQos()
{
	fdds::DataWriterQos qos              = fdds::DATAWRITER_QOS_DEFAULT;
	qos.reliability().kind               = fdds::RELIABLE_RELIABILITY_QOS;
	qos.durability().kind                = fdds::VOLATILE_DURABILITY_QOS;
	qos.history().kind                   = fdds::KEEP_LAST_HISTORY_QOS;
	qos.history().depth                  = 10;
	qos.liveliness().kind                = fdds::AUTOMATIC_LIVELINESS_QOS;
	qos.liveliness().lease_duration      = fdds::Duration_t(3, 0);
	qos.liveliness().announcement_period = fdds::Duration_t(1, 0);
	return qos;
}

class Endpoint
{
public:
	virtual ~Endpoint()                     = default;
	virtual const std::string &name() const = 0;
	virtual fdds::Condition &condition()    = 0;
	/// Answers every request received so far.
	virtual void Serve() = 0;
};

// One service: a request reader and a reply writer, both on `<namespace><name>/...`.
template <class RequestType, class ReplyType>
class Service final : public Endpoint
{
public:
	using Request = typename RequestType::type;
	using Reply   = typename ReplyType::type;
	/// True answers now; false keeps the request open, and whoever ends it writes its reply through Write.
	using Handler = std::function<bool(const Request &, Reply &)>;

	Service(Entities &entities, std::string name, Handler handler)
	    : entities_(entities), name_(std::move(name)), handler_(std::move(handler))
	{
		fdds::TypeSupport request_type(new RequestType());
		fdds::TypeSupport reply_type(new ReplyType());
		if (request_type.register_type(&entities_.participant) != fdds::RETCODE_OK ||
		    reply_type.register_type(&entities_.participant) != fdds::RETCODE_OK) {
			throw std::runtime_error("cannot register the DDS types of service " + name_);
		}
		const std::string base = entities_.topic_namespace + name_;
		request_topic_ =
		    entities_.participant.create_topic(base + "/Request", request_type.get_type_name(), fdds::TOPIC_QOS_DEFAULT);
		reply_topic_ =
		    entities_.participant.create_topic(base + "/Reply", reply_type.get_type_name(), fdds::TOPIC_QOS_DEFAULT);
		if (request_topic_ != nullptr && reply_topic_ != nullptr) {
			reader_ = entities_.subscriber.create_datareader(request_topic_, RequestReaderQos());
			writer_ = entities_.publisher.create_datawriter(reply_topic_, ReplyWriterQos());
		}
		if (reader_ != nullptr) {
			condition_ =
			    reader_->create_readcondition(fdds::NOT_READ_SAMPLE_STATE, fdds::ANY_VIEW_STATE, fdds::ANY_INSTANCE_STATE);
		}
		if (condition_ == nullptr || writer_ == nullptr) {
			Destroy();
			throw std::runtime_error("cannot create the DDS topics, reader or writer of " + base);
		}
	}

	~Service() override { Destroy(); }
	Service(const Service &)            = delete;
	Service &operator=(const Service &) = delete;

	const std::string &name() const override { return name_; }
	fdds::Condition &condition() override { return *condition_; }

	void Serve() override
	{
		Request request;
		fdds::SampleInfo info;
		while (reader_->take_next_sample(&request, &info) == fdds::RETCODE_OK) {
			if (!info.valid_data) {
				continue;
			}
			Reply reply;
			reply.header(request.header());
			bool answer = true;
			try {
				answer = handler_(request, reply);
			} catch (const std::exception &e) {
				// Still answered: the default reply reads as a failure, and the client must not wait for a timeout.
				CoreLog(CoreLogLevel::Warn, "[mujoco_nexus_dds] " + name_ + " failed: " + e.what());
			}
			if (answer) {
				Write(reply);
			}
		}
	}

	/// Any thread: a deferred reply is written by the thread that ends its request.
	void Write(const Reply &reply)
	{
		if (writer_->write(&reply) != fdds::RETCODE_OK) {
			CoreLog(CoreLogLevel::Warn, "[mujoco_nexus_dds] cannot write the " + name_ + " reply");
		}
	}

private:
	void Destroy()
	{
		if (condition_ != nullptr) {
			reader_->delete_readcondition(condition_);
			condition_ = nullptr;
		}
		if (reader_ != nullptr) {
			entities_.subscriber.delete_datareader(reader_);
			reader_ = nullptr;
		}
		if (writer_ != nullptr) {
			entities_.publisher.delete_datawriter(writer_);
			writer_ = nullptr;
		}
		for (auto **topic : { &request_topic_, &reply_topic_ }) {
			if (*topic != nullptr) {
				entities_.participant.delete_topic(*topic);
				*topic = nullptr;
			}
		}
	}

	Entities &entities_;
	std::string name_;
	Handler handler_;
	fdds::Topic *request_topic_     = nullptr;
	fdds::Topic *reply_topic_       = nullptr;
	fdds::DataReader *reader_       = nullptr;
	fdds::DataWriter *writer_       = nullptr;
	fdds::ReadCondition *condition_ = nullptr;
};

// A plain topic on `<namespace><name>`: the step feedback.
template <class PubSubType>
class TopicWriter
{
public:
	TopicWriter(Entities &entities, const std::string &name, const fdds::DataWriterQos &qos) : entities_(entities)
	{
		fdds::TypeSupport type(new PubSubType());
		const std::string topic_name = entities_.topic_namespace + name;
		if (type.register_type(&entities_.participant) == fdds::RETCODE_OK) {
			topic_ = entities_.participant.create_topic(topic_name, type.get_type_name(), fdds::TOPIC_QOS_DEFAULT);
		}
		if (topic_ != nullptr) {
			writer_ = entities_.publisher.create_datawriter(topic_, qos);
		}
		if (writer_ == nullptr) {
			Destroy();
			throw std::runtime_error("cannot create the DDS writer of " + topic_name);
		}
	}

	~TopicWriter() { Destroy(); }
	TopicWriter(const TopicWriter &)            = delete;
	TopicWriter &operator=(const TopicWriter &) = delete;

	void Write(const typename PubSubType::type &sample)
	{
		if (writer_->write(&sample) != fdds::RETCODE_OK) {
			CoreLog(CoreLogLevel::Warn, "[mujoco_nexus_dds] cannot write on " + topic_->get_name());
		}
	}

private:
	void Destroy()
	{
		if (writer_ != nullptr) {
			entities_.publisher.delete_datawriter(writer_);
			writer_ = nullptr;
		}
		if (topic_ != nullptr) {
			entities_.participant.delete_topic(topic_);
			topic_ = nullptr;
		}
	}

	Entities &entities_;
	fdds::Topic *topic_       = nullptr;
	fdds::DataWriter *writer_ = nullptr;
};

fdds::DataWriterQos StepFeedbackQos()
{
	fdds::DataWriterQos qos = fdds::DATAWRITER_QOS_DEFAULT;
	qos.reliability().kind  = fdds::RELIABLE_RELIABILITY_QOS;
	qos.durability().kind   = fdds::VOLATILE_DURABILITY_QOS;
	qos.history().kind      = fdds::KEEP_LAST_HISTORY_QOS;
	qos.history().depth     = 32;
	return qos;
}

// Runs step goals off the dispatcher thread: a goal lasts until its steps are done, and the dispatcher must stay
// free to serve the cancel, the unpause or the reset that ends it early.
class StepWorkers
{
public:
	~StepWorkers() { Join(); }

	/// False once joined: the adapter is going away and starts no more work.
	bool Start(std::function<void()> work)
	{
		std::lock_guard<std::mutex> lock(mutex_);
		if (closed_) {
			return false;
		}
		for (auto it = workers_.begin(); it != workers_.end();) {
			if (it->done->load()) {
				it->thread.join();
				it = workers_.erase(it);
			} else {
				++it;
			}
		}
		auto done = std::make_shared<std::atomic<bool>>(false);
		workers_.push_back(Worker{ std::thread([work = std::move(work), done] {
			                           work();
			                           done->store(true);
		                           }),
		                           done });
		return true;
	}

	void Join()
	{
		std::list<Worker> workers;
		{
			std::lock_guard<std::mutex> lock(mutex_);
			closed_ = true;
			workers.swap(workers_);
		}
		for (auto &worker : workers) {
			worker.thread.join();
		}
	}

private:
	struct Worker
	{
		std::thread thread;
		std::shared_ptr<std::atomic<bool>> done;
	};

	std::mutex mutex_;
	bool closed_ = false;
	std::list<Worker> workers_;
};

using GoalId = std::array<std::uint8_t, 16>;

// One step goal from acceptance to its result. The result requests that arrive before it ends wait here.
struct StepGoal
{
	StepGoal(const GoalId &goal_id, unsigned steps) : id(goal_id), num_steps(steps), steps_left(steps) {}

	const GoalId id;
	const unsigned num_steps;
	std::atomic<bool> cancel_requested{ false };

	std::mutex mutex;
	std::condition_variable changed;
	/// Set by the first feedback (the host admitted the steps), or false when the goal ended without one.
	std::optional<bool> admitted;
	bool finished = false;
	studio::StepResult result;
	unsigned steps_left;
	std::vector<RequestHeader> waiting_results;
};

// With the goal's mutex held.
void FillStepResult(const StepGoal &goal, StepResultReply &reply)
{
	reply.success(goal.result.status == studio::StepResult::Status::kSucceeded);
	reply.steps_left(static_cast<std::uint16_t>(goal.steps_left));
	reply.status_message(goal.result.message);
}

// Admission is one call into the host; this only bounds a host that does not answer.
constexpr std::chrono::seconds kStepAdmissionTimeout{ 5 };
// Ended goals kept for late result and cancel requests.
constexpr std::size_t kRememberedStepGoals = 32;

// Replies without a status_message field: the refusal still reaches the host log.
bool Report(const char *service, const ServiceOutcome &outcome)
{
	if (!outcome.success) {
		CoreLog(CoreLogLevel::Warn, std::string("[mujoco_nexus_dds] ") + service + " was refused: " + outcome.message);
	}
	return outcome.success;
}

template <class Reply>
void Answer(const ServiceOutcome &outcome, Reply &reply)
{
	reply.success(outcome.success);
	reply.status_message(outcome.message);
}

// --- payload conversions; the Handle* bodies take named-field quaternions and order them for the Core ---

studio::Pose ToApiPose(const Pose &pose)
{
	studio::Pose out;
	out.position    = { pose.position().x(), pose.position().y(), pose.position().z() };
	out.orientation = studio::Quaternion::FromXYZW(pose.orientation().x(), pose.orientation().y(),
	                                               pose.orientation().z(), pose.orientation().w());
	return out;
}

Vec3 ToVec3(double x, double y, double z)
{
	Vec3 out;
	out.x(x);
	out.y(y);
	out.z(z);
	return out;
}

Pose FromApiPose(const studio::Pose &in)
{
	Pose out;
	out.position(ToVec3(in.position[0], in.position[1], in.position[2]));
	Quat orientation;
	orientation.x(in.orientation.x());
	orientation.y(in.orientation.y());
	orientation.z(in.orientation.z());
	orientation.w(in.orientation.w());
	out.orientation(orientation);
	return out;
}

studio::EqParameters ToEqParameters(const EqualityConstraintParameters &msg)
{
	studio::EqParameters out;
	out.name        = msg.name();
	out.type        = msg.type().value();
	out.active      = msg.active();
	const auto &s   = msg.solver_parameters();
	out.solver      = { s.dmin(), s.dmax(), s.width(), s.midpoint(), s.power(), s.timeconst(), s.dampratio() };
	out.element1    = msg.element1();
	out.element2    = msg.element2();
	out.torquescale = msg.torquescale();
	out.anchor      = { msg.anchor().x(), msg.anchor().y(), msg.anchor().z() };
	out.relpose     = ToApiPose(msg.relpose());
	out.polycoef.assign(msg.polycoef().begin(), msg.polycoef().end());
	return out;
}

EqualityConstraintParameters FromEqParameters(const studio::EqParameters &in)
{
	EqualityConstraintParameters msg;
	msg.name(in.name);
	EqualityConstraintType type;
	type.value(static_cast<std::uint16_t>(in.type));
	msg.type(type);
	msg.active(in.active);
	SolverParameters solver;
	solver.dmin(in.solver[0]);
	solver.dmax(in.solver[1]);
	solver.width(in.solver[2]);
	solver.midpoint(in.solver[3]);
	solver.power(in.solver[4]);
	solver.timeconst(in.solver[5]);
	solver.dampratio(in.solver[6]);
	msg.solver_parameters(solver);
	msg.element1(in.element1);
	msg.element2(in.element2);
	msg.torquescale(in.torquescale);
	msg.anchor(ToVec3(in.anchor[0], in.anchor[1], in.anchor[2]));
	msg.relpose(FromApiPose(in.relpose));
	msg.polycoef(in.polycoef);
	return msg;
}

// Every Runtime Options member by kind; the canonical names are those of the Core's parser.
// clang-format off
#define MJR_DDS_OPTION_INTS(X) \
	X(integrator)              \
	X(cone)                    \
	X(jacobian)                \
	X(solver)                  \
	X(disableactuator)         \
	X(iterations)              \
	X(ls_iterations)           \
	X(noslip_iterations)       \
	X(ccd_iterations)          \
	X(sdf_iterations)          \
	X(sdf_initpoints)
#define MJR_DDS_OPTION_DOUBLES(X) \
	X(timestep)                   \
	X(tolerance)                  \
	X(ls_tolerance)               \
	X(noslip_tolerance)           \
	X(ccd_tolerance)              \
	X(density)                    \
	X(viscosity)                  \
	X(impratio)                   \
	X(margin)
#define MJR_DDS_OPTION_ARRAYS(X) \
	X(gravity)                   \
	X(wind)                      \
	X(magnetic)                  \
	X(solimp)                    \
	X(solref)                    \
	X(friction)
#define MJR_DDS_OPTION_BOOLS(X) \
	X(constraint_disabled)      \
	X(equality_disabled)        \
	X(frictionloss_disabled)    \
	X(limit_disabled)           \
	X(contact_disabled)         \
	X(passive_disabled)         \
	X(gravity_disabled)         \
	X(clampctrl_disabled)       \
	X(warmstart_disabled)       \
	X(filterparent_disabled)    \
	X(actuation_disabled)       \
	X(refsafe_disabled)         \
	X(sensor_disabled)          \
	X(midphase_disabled)        \
	X(eulerdamp_disabled)       \
	X(override_contacts)        \
	X(energy)                   \
	X(fwd_inv)                  \
	X(inv_discrete)             \
	X(multiccd)                 \
	X(island)
// clang-format on

template <std::size_t N>
std::string SpaceDelimited(const std::array<double, N> &values)
{
	std::ostringstream text;
	text.imbue(std::locale::classic());
	text.precision(17);
	for (std::size_t i = 0; i < N; ++i) {
		text << (i == 0 ? "" : " ") << values[i];
	}
	return text.str();
}

// The typed patch as the Core's one Runtime Options transaction takes it: nothing is validated or applied here.
std::vector<RuntimeOptionInput> ToRuntimeOptionInputs(const RuntimeOptionsPatch &patch)
{
	std::vector<RuntimeOptionInput> input;
#define MJR_DDS_INPUT(name, convert)                             \
	if (patch.name().has_value()) {                               \
		input.push_back({ #name, convert(patch.name().value()) }); \
	}
#define MJR_DDS_INT_INPUT(name) MJR_DDS_INPUT(name, static_cast<std::int64_t>)
#define MJR_DDS_DOUBLE_INPUT(name) MJR_DDS_INPUT(name, static_cast<double>)
#define MJR_DDS_ARRAY_INPUT(name) MJR_DDS_INPUT(name, SpaceDelimited)
#define MJR_DDS_BOOL_INPUT(name) MJR_DDS_INPUT(name, static_cast<bool>)
	MJR_DDS_OPTION_INTS(MJR_DDS_INT_INPUT)
	MJR_DDS_OPTION_DOUBLES(MJR_DDS_DOUBLE_INPUT)
	MJR_DDS_OPTION_ARRAYS(MJR_DDS_ARRAY_INPUT)
	MJR_DDS_OPTION_BOOLS(MJR_DDS_BOOL_INPUT)
#undef MJR_DDS_BOOL_INPUT
#undef MJR_DDS_ARRAY_INPUT
#undef MJR_DDS_DOUBLE_INPUT
#undef MJR_DDS_INT_INPUT
#undef MJR_DDS_INPUT
	return input;
}

RuntimeOptionsSnapshot ToDdsSnapshot(const ::mujoco_nexus::RuntimeOptionsSnapshot &snapshot)
{
	RuntimeOptionsSnapshot out;
#define MJR_DDS_COPY(name) out.name(snapshot.name);
	MJR_DDS_OPTION_INTS(MJR_DDS_COPY)
	MJR_DDS_OPTION_DOUBLES(MJR_DDS_COPY)
	MJR_DDS_OPTION_ARRAYS(MJR_DDS_COPY)
	MJR_DDS_OPTION_BOOLS(MJR_DDS_COPY)
#undef MJR_DDS_COPY
	return out;
}

#undef MJR_DDS_OPTION_BOOLS
#undef MJR_DDS_OPTION_ARRAYS
#undef MJR_DDS_OPTION_DOUBLES
#undef MJR_DDS_OPTION_INTS

struct RuntimeOptionsOutcome : ServiceOutcome
{
	std::optional<RuntimeOptionsTransactionResult> transaction;
};

template <class Reply>
void AnswerRuntimeOptions(const RuntimeOptionsOutcome &outcome, Reply &reply)
{
	if (!outcome.transaction.has_value()) {
		reply.ok(false);
		reply.message(outcome.message);
		return;
	}
	const auto &transaction = *outcome.transaction;
	reply.ok(transaction.ok());
	reply.epoch(transaction.epoch.value());
	if (transaction.error.has_value()) {
		reply.field(transaction.error->field);
		reply.message(transaction.error->message);
	}
	if (transaction.effective.has_value()) {
		reply.effective(ToDdsSnapshot(*transaction.effective));
	}
}

template <typename Fn>
RuntimeOptionsOutcome RuntimeOptionsCall(Fn &&fn)
{
	RuntimeOptionsOutcome outcome;
	try {
		outcome.transaction = fn();
		outcome.success     = true;
	} catch (const std::exception &e) {
		outcome.message = e.what();
	}
	return outcome;
}

} // namespace

struct ControlApiAdapter::Impl
{
	Impl(fdds::DomainParticipant &participant, MiddlewareCore &core, ControlApiAdapterOptions adapter_options)
	    : gate(core), options(std::move(adapter_options))
	{
		if (!options.topic_namespace.empty() && options.topic_namespace.back() != '/') {
			options.topic_namespace += '/';
		}
		auto *publisher  = participant.create_publisher(fdds::PUBLISHER_QOS_DEFAULT);
		auto *subscriber = participant.create_subscriber(fdds::SUBSCRIBER_QOS_DEFAULT);
		if (publisher == nullptr || subscriber == nullptr) {
			if (publisher != nullptr) {
				participant.delete_publisher(publisher);
			}
			if (subscriber != nullptr) {
				participant.delete_subscriber(subscriber);
			}
			throw std::runtime_error("cannot create the DDS publisher and subscriber of the Control API");
		}
		entities = std::make_unique<Entities>(Entities{ participant, *publisher, *subscriber, options.topic_namespace });
		try {
			RegisterServices();
			RegisterAttachDetach();
			RegisterStep();
			for (auto &service : services) {
				waitset.attach_condition(service->condition());
				by_condition.emplace(&service->condition(), service.get());
			}
			waitset.attach_condition(stop_condition);
		} catch (...) {
			DeleteEntities();
			throw;
		}
		worker = std::thread([this] { Run(); });
	}

	~Impl()
	{
		stopping.store(true);
		stop_condition.set_trigger_value(true);
		if (worker.joinable()) {
			worker.join();
		}
		// The goal threads write feedback and result replies, so they end before the writers go.
		draining.store(true);
		step_workers.Join();
		DeleteEntities();
	}

	void DeleteEntities()
	{
		for (auto &service : services) {
			waitset.detach_condition(service->condition());
		}
		waitset.detach_condition(stop_condition);
		step_result = nullptr;
		services.clear();
		step_feedback.reset();
		entities->participant.delete_publisher(&entities->publisher);
		entities->participant.delete_subscriber(&entities->subscriber);
	}

	void Run()
	{
		fdds::ConditionSeq active;
		while (!stopping.load()) {
			active.clear();
			if (waitset.wait(active, fdds::Duration_t(1, 0)) != fdds::RETCODE_OK) {
				continue;
			}
			for (auto *condition : active) {
				const auto it = by_condition.find(condition);
				if (it != by_condition.end()) {
					it->second->Serve();
				}
			}
		}
	}

	/// `handler(request, reply)` answers when it returns void or true; see Service::Handler.
	template <class RequestType, class ReplyType, class Handler>
	Service<RequestType, ReplyType> &Add(const char *name, Handler handler)
	{
		using ServiceType = Service<RequestType, ReplyType>;
		using Request     = typename ServiceType::Request;
		using Reply       = typename ServiceType::Reply;
		auto service      = std::make_unique<ServiceType>(
          *entities, name, [handler = std::move(handler)](const Request &request, Reply &reply) {
             if constexpr (std::is_same_v<std::invoke_result_t<const Handler &, const Request &, Reply &>, bool>) {
                return handler(request, reply);
             } else {
                handler(request, reply);
                return true;
             }
          });
		auto &added = *service;
		services.push_back(std::move(service));
		return added;
	}

	void RegisterServices();
	void RegisterAttachDetach();
	void RegisterStep();
	void RunStepGoal(StepGoal &goal);
	/// With step_mutex held.
	std::shared_ptr<StepGoal> FindStepGoal(const GoalId &id) const;

	studio::ControlApiGate gate;
	ControlApiAdapterOptions options;
	std::unique_ptr<Entities> entities;
	std::vector<std::unique_ptr<Endpoint>> services;
	std::unordered_map<fdds::Condition *, Endpoint *> by_condition;
	fdds::WaitSet waitset;
	fdds::GuardCondition stop_condition;
	std::atomic<bool> stopping{ false };
	std::thread worker;

	// Step action. step_mutex orders before a goal's own mutex.
	std::unique_ptr<TopicWriter<StepFeedbackPubSubType>> step_feedback;
	Service<StepResultRequestPubSubType, StepResultReplyPubSubType> *step_result = nullptr;
	std::mutex step_mutex;
	std::shared_ptr<StepGoal> active_step_goal;
	std::deque<std::shared_ptr<StepGoal>> step_goals;
	/// Set by Drain: running goals are canceled and no new goal starts.
	std::atomic<bool> draining{ false };
	StepWorkers step_workers;
};

void ControlApiAdapter::Impl::RegisterServices()
{
	using namespace studio;

	Add<SetPauseRequestPubSubType, SetPauseReplyPubSubType>(
	    "set_pause", [this](const SetPauseRequest &req, SetPauseReply &res) {
		    const auto out =
		        gate.Run([&](MiddlewareCore &core) { return HandleSetPause(core, req.paused(), req.admin_hash()); });
		    res.success(Report("set_pause", out));
	    });
	// The request hash goes into the same gate as every other mutating request: the ROS Empty shape has none.
	Add<ResetRequestPubSubType, ResetReplyPubSubType>("reset", [this](const ResetRequest &req, ResetReply &res) {
		Answer(gate.Run([&](MiddlewareCore &core) { return HandleReset(core, req.admin_hash()); }), res);
	});
	Add<ShutdownRequestPubSubType, ShutdownReplyPubSubType>(
	    "shutdown", [this](const ShutdownRequest &req, ShutdownReply &res) {
		    Answer(gate.Run([&](MiddlewareCore &core) { return HandleShutdown(core, req.admin_hash()); }), res);
	    });
	Add<ReloadRequestPubSubType, ReloadReplyPubSubType>("reload", [this](const ReloadRequest &req, ReloadReply &res) {
		Answer(gate.Run([&](MiddlewareCore &core) { return HandleReload(core, req.model(), req.admin_hash()); }), res);
	});
	Add<ReloadWorldRequestPubSubType, ReloadWorldReplyPubSubType>(
	    "reload_world", [this](const ReloadWorldRequest &req, ReloadWorldReply &res) {
		    Answer(gate.Run([&](MiddlewareCore &core) {
			    return HandleReloadWorld(core, req.model(), req.admin_hash(), req.set_pose(), ToApiPose(req.pose()));
		    }),
		           res);
	    });
	Add<SetRtFactorRequestPubSubType, SetRtFactorReplyPubSubType>("set_rt_factor", [this](const SetRtFactorRequest &req,
	                                                                                      SetRtFactorReply &res) {
		const auto out =
		    gate.Run([&](MiddlewareCore &core) { return HandleSetRealTimeFactor(core, req.value(), req.admin_hash()); });
		res.success(Report("set_rt_factor", out));
	});
	Add<LoadInitialJointStatesRequestPubSubType, LoadInitialJointStatesReplyPubSubType>(
	    "load_initial_joint_states", [this](const LoadInitialJointStatesRequest &, LoadInitialJointStatesReply &res) {
		    ServiceOutcome out;
		    try {
			    // Read outside the gate, as on ROS: a read must not hold up quitting.
			    const InitialJointStates states =
			        options.read_initial_joint_states ? options.read_initial_joint_states() : InitialJointStates{};
			    out = gate.Run([&](MiddlewareCore &core) { return HandleLoadInitialJointStates(core, states); });
		    } catch (const std::exception &e) {
			    out.message = e.what();
		    }
		    Answer(out, res);
	    });
	Add<SetGravityRequestPubSubType, SetGravityReplyPubSubType>("set_gravity", [this](const SetGravityRequest &req,
	                                                                                  SetGravityReply &res) {
		Answer(gate.Run([&](MiddlewareCore &core) { return HandleSetGravity(core, req.gravity(), req.admin_hash()); }),
		       res);
	});
	Add<GetGravityRequestPubSubType, GetGravityReplyPubSubType>(
	    "get_gravity", [this](const GetGravityRequest &req, GetGravityReply &res) {
		    const auto out = gate.Run([&](MiddlewareCore &core) { return HandleGetGravity(core, req.admin_hash()); });
		    Answer(out, res);
		    res.gravity(out.gravity);
	    });
	Add<SetBodyStateRequestPubSubType, SetBodyStateReplyPubSubType>(
	    "set_body_state", [this](const SetBodyStateRequest &req, SetBodyStateReply &res) {
		    // The DDS pose and twist are world frame: they carry no frame to check.
		    const auto &state = req.state();
		    BodyStateRequest request;
		    request.name       = state.name();
		    request.pose       = ToApiPose(state.pose());
		    const auto &twist  = state.twist();
		    request.twist      = { twist.linear().x(),  twist.linear().y(),  twist.linear().z(),
			                        twist.angular().x(), twist.angular().y(), twist.angular().z() };
		    request.mass       = state.mass();
		    request.set_pose   = req.set_pose();
		    request.set_twist  = req.set_twist();
		    request.set_mass   = req.set_mass();
		    request.reset_qpos = req.reset_qpos();
		    Answer(gate.Run([&](MiddlewareCore &core) { return HandleSetBodyState(core, request, req.admin_hash()); }),
		           res);
	    });
	Add<GetBodyStateRequestPubSubType, GetBodyStateReplyPubSubType>(
	    "get_body_state", [this](const GetBodyStateRequest &req, GetBodyStateReply &res) {
		    const auto out =
		        gate.Run([&](MiddlewareCore &core) { return HandleGetBodyState(core, req.name(), req.admin_hash()); });
		    Answer(out, res);
		    if (out.success) {
			    BodyState state;
			    state.name(out.name);
			    state.pose(FromApiPose(out.pose));
			    Twist twist;
			    twist.linear(ToVec3(out.twist[0], out.twist[1], out.twist[2]));
			    twist.angular(ToVec3(out.twist[3], out.twist[4], out.twist[5]));
			    state.twist(twist);
			    state.mass(static_cast<float>(out.mass));
			    res.state(state);
		    }
	    });
	Add<SetGeomPropertiesRequestPubSubType, SetGeomPropertiesReplyPubSubType>(
	    "set_geom_properties", [this](const SetGeomPropertiesRequest &req, SetGeomPropertiesReply &res) {
		    const auto &p = req.properties();
		    GeomPropertiesRequest request;
		    request.name         = p.name();
		    request.type         = p.type().value();
		    request.body_mass    = p.body_mass();
		    request.friction     = { p.friction_slide(), p.friction_spin(), p.friction_roll() };
		    request.size         = { p.size_0(), p.size_1(), p.size_2() };
		    request.set_type     = req.set_type();
		    request.set_mass     = req.set_mass();
		    request.set_friction = req.set_friction();
		    request.set_size     = req.set_size();
		    Answer(
		        gate.Run([&](MiddlewareCore &core) { return HandleSetGeomProperties(core, request, req.admin_hash()); }),
		        res);
	    });
	Add<GetGeomPropertiesRequestPubSubType, GetGeomPropertiesReplyPubSubType>(
	    "get_geom_properties", [this](const GetGeomPropertiesRequest &req, GetGeomPropertiesReply &res) {
		    const auto out = gate.Run(
		        [&](MiddlewareCore &core) { return HandleGetGeomProperties(core, req.geom_name(), req.admin_hash()); });
		    Answer(out, res);
		    if (out.success) {
			    GeomProperties p;
			    p.name(out.name);
			    GeomType type;
			    type.value(static_cast<std::uint16_t>(out.type));
			    p.type(type);
			    p.body_mass(static_cast<float>(out.body_mass));
			    p.friction_slide(static_cast<float>(out.friction[0]));
			    p.friction_spin(static_cast<float>(out.friction[1]));
			    p.friction_roll(static_cast<float>(out.friction[2]));
			    p.size_0(static_cast<float>(out.size[0]));
			    p.size_1(static_cast<float>(out.size[1]));
			    p.size_2(static_cast<float>(out.size[2]));
			    res.properties(p);
		    }
	    });
	Add<SetEqConstraintParametersRequestPubSubType, SetEqConstraintParametersReplyPubSubType>(
	    "set_eq_constraint_parameters",
	    [this](const SetEqConstraintParametersRequest &req, SetEqConstraintParametersReply &res) {
		    std::vector<EqParameters> parameters;
		    parameters.reserve(req.parameters().size());
		    for (const auto &msg : req.parameters()) {
			    parameters.push_back(ToEqParameters(msg));
		    }
		    Answer(gate.Run(
		               [&](MiddlewareCore &core) { return HandleSetEqConstraints(core, parameters, req.admin_hash()); }),
		           res);
	    });
	Add<GetEqConstraintParametersRequestPubSubType, GetEqConstraintParametersReplyPubSubType>(
	    "get_eq_constraint_parameters",
	    [this](const GetEqConstraintParametersRequest &req, GetEqConstraintParametersReply &res) {
		    const auto out = gate.Run(
		        [&](MiddlewareCore &core) { return HandleGetEqConstraints(core, req.names(), req.admin_hash()); });
		    Answer(out, res);
		    for (const auto &parameters : out.parameters) {
			    res.parameters().push_back(FromEqParameters(parameters));
		    }
	    });
	// The three queries below have no failure field, as on ROS: a refusal leaves the payload default and is logged;
	// sim info and the loading state carry the reason in their description.
	Add<GetSimInfoRequestPubSubType, GetSimInfoReplyPubSubType>(
	    "get_sim_info", [this](const GetSimInfoRequest &, GetSimInfoReply &res) {
		    const auto out = gate.Run([](MiddlewareCore &core) { return HandleGetSimInfo(core); });
		    SimInfo state;
		    StateUint loading;
		    if (!Report("get_sim_info", out)) {
			    loading.description(out.message);
			    state.loading_state(loading);
			    res.state(state);
			    return;
		    }
		    state.model_path(out.info.model_path);
		    state.model_valid(out.info.model_valid);
		    state.load_count(static_cast<std::uint16_t>(out.info.load_count));
		    loading.value(static_cast<std::uint8_t>(out.info.loading_state));
		    loading.description(out.info.loading_description);
		    state.loading_state(loading);
		    state.paused(out.info.paused);
		    state.pending_sim_steps(static_cast<std::uint16_t>(out.info.pending_sim_steps));
		    state.rt_measured(out.info.rt_measured);
		    state.rt_setting(out.info.rt_setting);
		    res.state(state);
	    });
	Add<GetLoadingRequestStateRequestPubSubType, GetLoadingRequestStateReplyPubSubType>(
	    "get_loading_request_state", [this](const GetLoadingRequestStateRequest &, GetLoadingRequestStateReply &res) {
		    const auto out = gate.Run([](MiddlewareCore &core) { return HandleGetLoadingState(core); });
		    StateUint state;
		    if (Report("get_loading_request_state", out)) {
			    state.value(static_cast<std::uint8_t>(out.value));
			    state.description(out.description);
		    } else {
			    state.description(out.message);
		    }
		    res.state(state);
	    });
	Add<GetPluginStatsRequestPubSubType, GetPluginStatsReplyPubSubType>(
	    "get_plugin_stats", [this](const GetPluginStatsRequest &, GetPluginStatsReply &res) {
		    const auto out = gate.Run([](MiddlewareCore &core) { return HandleGetPluginStats(core); });
		    if (!Report("get_plugin_stats", out)) {
			    return;
		    }
		    for (const auto &stat : out.stats) {
			    PluginStats msg;
			    msg.plugin_type(stat.type);
			    msg.load_time(static_cast<float>(stat.load_time));
			    msg.reset_time(static_cast<float>(stat.reset_time));
			    msg.ema_steptime_control(static_cast<float>(stat.ema_steptime_control));
			    msg.ema_steptime_passive(static_cast<float>(stat.ema_steptime_passive));
			    msg.ema_steptime_render(static_cast<float>(stat.ema_steptime_render));
			    msg.ema_steptime_last_stage(static_cast<float>(stat.ema_steptime_last_stage));
			    res.stats().push_back(std::move(msg));
		    }
	    });
	// Reads need no admin hash, as ROS parameters are readable without one.
	Add<GetRuntimeOptionsRequestPubSubType, GetRuntimeOptionsReplyPubSubType>(
	    "get_runtime_options", [this](const GetRuntimeOptionsRequest &, GetRuntimeOptionsReply &res) {
		    AnswerRuntimeOptions(gate.Run([](MiddlewareCore &core) {
			    return RuntimeOptionsCall([&] { return core.GetRuntimeOptions(); });
		    }),
		                         res);
	    });
	Add<ApplyRuntimeOptionsRequestPubSubType, ApplyRuntimeOptionsReplyPubSubType>(
	    "apply_runtime_options", [this](const ApplyRuntimeOptionsRequest &req, ApplyRuntimeOptionsReply &res) {
		    const auto input = ToRuntimeOptionInputs(req.patch());
		    AnswerRuntimeOptions(gate.Run([&](MiddlewareCore &core) {
			    if (core.eval_mode() && !core.VerifyAdminHash(req.admin_hash())) {
				    RuntimeOptionsOutcome refused;
				    refused.message = "Unauthorized runtime options request: wrong admin_hash";
				    return refused;
			    }
			    return RuntimeOptionsCall([&] { return core.ApplyRuntimeOptions(input); });
		    }),
		                         res);
	    });
}

// The attach_model / detach_body services: they check the payload and the hash, and block until the host's edit is
// done. They run behind the same gate as every other service.
void ControlApiAdapter::Impl::RegisterAttachDetach()
{
	Add<AttachModelRequestPubSubType, AttachModelReplyPubSubType>(
	    "attach_model", [this](const AttachModelRequest &req, AttachModelReply &res) {
		    const auto out = gate.Run([&](MiddlewareCore &core) {
			    return studio::HandleAttachModel(core, req.admin_hash(), req.parent_name(), req.mjcf(), req.model_path());
		    });
		    res.success(out.success);
		    res.status_message(out.message);
		    res.attached_body_name(out.attached_body_name);
	    });
	Add<DetachBodyRequestPubSubType, DetachBodyReplyPubSubType>(
	    "detach_body", [this](const DetachBodyRequest &req, DetachBodyReply &res) {
		    const auto out = gate.Run(
		        [&](MiddlewareCore &core) { return studio::HandleDetachBody(core, req.admin_hash(), req.body_name()); });
		    res.success(out.success);
		    res.status_message(out.message);
	    });
}

// The ROS step action as goal, result and cancel requests plus a feedback topic. The goal reply waits only for the
// host's admission; the steps run on a goal thread, and a result request is answered once the goal has ended.
void ControlApiAdapter::Impl::RegisterStep()
{
	step_feedback = std::make_unique<TopicWriter<StepFeedbackPubSubType>>(*entities, "step/feedback", StepFeedbackQos());
	Add<StepGoalRequestPubSubType, StepGoalReplyPubSubType>(
	    "step/goal", [this](const StepGoalRequest &req, StepGoalReply &res) {
		    const auto refuse = [&res](const std::string &message) {
			    CoreLog(CoreLogLevel::Warn, "[mujoco_nexus_dds] step goal was refused: " + message);
			    res.accepted(false);
			    res.status_message(message);
		    };
		    std::shared_ptr<StepGoal> goal;
		    {
			    std::lock_guard<std::mutex> lock(step_mutex);
			    if (draining.load()) {
				    return refuse(studio::kControlApiClosedMessage);
			    }
			    if (active_step_goal != nullptr) {
				    std::lock_guard<std::mutex> active_lock(active_step_goal->mutex);
				    if (!active_step_goal->finished) {
					    return refuse("Another step goal is running");
				    }
			    }
			    if (FindStepGoal(req.goal_id()) != nullptr) {
				    return refuse("The goal_id is already taken");
			    }
			    goal = std::make_shared<StepGoal>(req.goal_id(), req.num_steps());
			    if (!step_workers.Start([this, goal] { RunStepGoal(*goal); })) {
				    return refuse(studio::kControlApiClosedMessage);
			    }
			    active_step_goal = goal;
			    step_goals.push_back(goal);
			    if (step_goals.size() > kRememberedStepGoals) {
				    step_goals.pop_front();
			    }
		    }
		    std::unique_lock<std::mutex> lock(goal->mutex);
		    if (!goal->changed.wait_for(lock, kStepAdmissionTimeout, [&] { return goal->admitted.has_value(); })) {
			    goal->cancel_requested.store(true);
			    lock.unlock();
			    return refuse("The host did not admit the steps in time; the goal was canceled");
		    }
		    if (!*goal->admitted) {
			    const std::string message = goal->result.message;
			    lock.unlock();
			    return refuse(message);
		    }
		    res.accepted(true);
	    });
	step_result = &Add<StepResultRequestPubSubType, StepResultReplyPubSubType>(
	    "step/result", [this](const StepResultRequest &req, StepResultReply &res) {
		    std::shared_ptr<StepGoal> goal;
		    {
			    std::lock_guard<std::mutex> lock(step_mutex);
			    goal = FindStepGoal(req.goal_id());
		    }
		    if (goal == nullptr) {
			    res.success(false);
			    res.status_message("Unknown step goal");
			    return true;
		    }
		    std::lock_guard<std::mutex> lock(goal->mutex);
		    if (!goal->finished) {
			    goal->waiting_results.push_back(req.header());
			    return false;
		    }
		    FillStepResult(*goal, res);
		    return true;
	    });
	Add<StepCancelRequestPubSubType, StepCancelReplyPubSubType>(
	    "step/cancel", [this](const StepCancelRequest &req, StepCancelReply &res) {
		    std::shared_ptr<StepGoal> goal;
		    {
			    std::lock_guard<std::mutex> lock(step_mutex);
			    goal = FindStepGoal(req.goal_id());
		    }
		    if (goal == nullptr) {
			    res.canceled(false);
			    return;
		    }
		    std::lock_guard<std::mutex> lock(goal->mutex);
		    res.canceled(!goal->finished);
		    if (!goal->finished) {
			    goal->cancel_requested.store(true);
		    }
	    });
}

void ControlApiAdapter::Impl::RunStepGoal(StepGoal &goal)
{
	// Unpause, reset, reload and shutdown cancel the host's pending steps, so they preempt the goal as on ROS.
	const auto out = gate.Run([&](MiddlewareCore &core) {
		return studio::HandleStep(
		    core, goal.num_steps, [&] { return goal.cancel_requested.load() || draining.load(); },
		    [&](unsigned left) {
			    {
				    std::lock_guard<std::mutex> lock(goal.mutex);
				    goal.steps_left = left;
				    if (!goal.admitted.has_value()) {
					    goal.admitted = true;
					    goal.changed.notify_all();
				    }
			    }
			    StepFeedback feedback;
			    feedback.goal_id(goal.id);
			    feedback.steps_left(static_cast<std::uint16_t>(left));
			    step_feedback->Write(feedback);
		    });
	});
	StepResultReply reply;
	std::vector<RequestHeader> waiting;
	{
		std::lock_guard<std::mutex> lock(goal.mutex);
		if (!goal.admitted.has_value()) {
			goal.admitted = false;
		}
		goal.finished   = true;
		goal.result     = out;
		goal.steps_left = *goal.admitted ? out.steps_left : goal.num_steps;
		FillStepResult(goal, reply);
		waiting.swap(goal.waiting_results);
		goal.changed.notify_all();
	}
	for (const auto &header : waiting) {
		reply.header(header);
		step_result->Write(reply);
	}
}

std::shared_ptr<StepGoal> ControlApiAdapter::Impl::FindStepGoal(const GoalId &id) const
{
	for (const auto &goal : step_goals) {
		if (goal->id == id) {
			return goal;
		}
	}
	return nullptr;
}

ControlApiAdapter::ControlApiAdapter(fdds::DomainParticipant &participant, MiddlewareCore &core,
                                     ControlApiAdapterOptions options)
    : impl_(std::make_unique<Impl>(participant, core, std::move(options)))
{
}

ControlApiAdapter::~ControlApiAdapter() = default;

bool ControlApiAdapter::Drain(std::chrono::milliseconds timeout)
{
	impl_->draining.store(true);
	const bool drained = impl_->gate.Close(timeout);
	// A goal thread ends with its gate call, so it is joined only once the gate has drained.
	if (drained) {
		impl_->step_workers.Join();
	}
	return drained;
}

std::vector<std::string> ControlApiAdapter::ServiceNames() const
{
	std::vector<std::string> names;
	names.reserve(impl_->services.size());
	for (const auto &service : impl_->services) {
		names.push_back(service->name());
	}
	return names;
}

} // namespace mujoco_nexus::dds
