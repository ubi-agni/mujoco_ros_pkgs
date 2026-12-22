// The DDS Control API adapter against a live Studio host in this process: a plain FastDDS client on its own
// participant drives the host through request/reply topics only.

#include <mujoco_nexus/dds/control_api_adapter.hpp>
#include <mujoco_nexus/middleware/middleware_core.hpp>
#include <mujoco_nexus/studio/control_api_service.hpp>
#include <mujoco_nexus/studio/studio_host_harness.hpp>

#include <mujoco_nexus_dds_msgs/ControlPubSubTypes.hpp>
#include <mujoco_nexus_dds_msgs/RuntimeOptionsPubSubTypes.hpp>
#include <mujoco_nexus_dds_msgs/StepPubSubTypes.hpp>

#include "rpc_test_client.hpp"

#include <fastdds/dds/domain/DomainParticipantFactory.hpp>

#include <gtest/gtest.h>

#include <unistd.h>

#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace {

namespace fdds = eprosima::fastdds::dds;
using mujoco_nexus::dds::ControlApiAdapter;
using mujoco_nexus::dds::ControlApiAdapterOptions;
using mujoco_nexus::dds::testing::RpcTestClient;
using mujoco_nexus::dds::testing::TopicTestReader;
using mujoco_nexus::studio::HandleGetSimInfo;
using mujoco_nexus::studio::testing::StudioHostHarness;
using mujoco_nexus::studio::testing::StudioHostHarnessOptions;
using namespace std::chrono_literals;

constexpr auto kCallTimeout = 10s;

// A domain of this test process only, so parallel test runs never answer each other.
int TestDomain()
{
	return 100 + static_cast<int>(getpid() % 100);
}

fdds::DomainParticipant *CreateParticipant()
{
	auto *participant =
	    fdds::DomainParticipantFactory::get_instance()->create_participant(TestDomain(), fdds::PARTICIPANT_QOS_DEFAULT);
	if (participant == nullptr) {
		throw std::runtime_error("cannot create a DDS participant");
	}
	return participant;
}

void DeleteParticipant(fdds::DomainParticipant *&participant)
{
	if (participant != nullptr) {
		participant->delete_contained_entities();
		fdds::DomainParticipantFactory::get_instance()->delete_participant(participant);
		participant = nullptr;
	}
}

class ControlApiAdapterTest : public ::testing::Test
{
protected:
	void SetUp() override
	{
		ASSERT_EQ(setenv("HOME", TEST_STUDIO_HOME, 1), 0);
		harness_.Start(HarnessOptions());
		server_participant_ = CreateParticipant();
		client_participant_ = CreateParticipant();
		ControlApiAdapterOptions adapter_options;
		adapter_options.topic_namespace = "mujoco/adapter_test_" + std::to_string(getpid()) + "/";
		namespace_                      = adapter_options.topic_namespace;
		adapter_ = std::make_unique<ControlApiAdapter>(*server_participant_, harness_.handle().core(), adapter_options);
	}

	void TearDown() override
	{
		if (adapter_) {
			EXPECT_TRUE(adapter_->Drain(5s));
			adapter_.reset();
		}
		DeleteParticipant(client_participant_);
		DeleteParticipant(server_participant_);
		harness_.Shutdown();
	}

	virtual StudioHostHarnessOptions HarnessOptions() const
	{
		StudioHostHarnessOptions options;
		options.modelfile = TEST_MODEL_FILE;
		return options;
	}

	mujoco_nexus::middleware::MiddlewareCore &core() { return harness_.handle().core(); }

	/// One request on a client of its own. nullopt when the server was not found or did not reply in time.
	template <class RequestType, class ReplyType>
	std::optional<typename ReplyType::type> CallOnce(const std::string &service, typename RequestType::type request)
	{
		RpcTestClient<RequestType, ReplyType> client(*client_participant_, namespace_ + service);
		if (!client.WaitForServer(kCallTimeout)) {
			ADD_FAILURE() << "no " << service << " server on " << namespace_;
			return std::nullopt;
		}
		return client.Call(std::move(request), kCallTimeout);
	}

	std::optional<mujoco_nexus::dds::SetPauseReply> SetPause(bool paused, const std::string &admin_hash = "")
	{
		mujoco_nexus::dds::SetPauseRequest request;
		request.paused(paused);
		request.admin_hash(admin_hash);
		return CallOnce<mujoco_nexus::dds::SetPauseRequestPubSubType, mujoco_nexus::dds::SetPauseReplyPubSubType>(
		    "set_pause", request);
	}

	std::optional<mujoco_nexus::dds::ShutdownReply> Shutdown(const std::string &admin_hash)
	{
		mujoco_nexus::dds::ShutdownRequest request;
		request.admin_hash(admin_hash);
		return CallOnce<mujoco_nexus::dds::ShutdownRequestPubSubType, mujoco_nexus::dds::ShutdownReplyPubSubType>(
		    "shutdown", request);
	}

	std::optional<mujoco_nexus::dds::ResetReply> Reset(const std::string &admin_hash)
	{
		mujoco_nexus::dds::ResetRequest request;
		request.admin_hash(admin_hash);
		return CallOnce<mujoco_nexus::dds::ResetRequestPubSubType, mujoco_nexus::dds::ResetReplyPubSubType>("reset",
		                                                                                                    request);
	}

	/// True once the Studio server has ended on its own (an accepted shutdown).
	bool WaitForHostExit(std::chrono::milliseconds timeout)
	{
		const auto deadline = std::chrono::steady_clock::now() + timeout;
		while (harness_.ready() && std::chrono::steady_clock::now() < deadline) {
			std::this_thread::sleep_for(20ms);
		}
		return !harness_.ready();
	}

	/// True once the host reports `paused`. A set_pause reply means the request was queued to Studio, whose
	/// earlier queued requests (an unpause) may still settle after it, so a read right after the reply can race.
	bool WaitForPaused(bool paused, std::chrono::milliseconds timeout = 5s)
	{
		const auto deadline = std::chrono::steady_clock::now() + timeout;
		while (HandleGetSimInfo(core()).info.paused != paused && std::chrono::steady_clock::now() < deadline) {
			std::this_thread::sleep_for(10ms);
		}
		return HandleGetSimInfo(core()).info.paused == paused;
	}

	StudioHostHarness harness_;
	fdds::DomainParticipant *server_participant_ = nullptr;
	fdds::DomainParticipant *client_participant_ = nullptr;
	std::unique_ptr<ControlApiAdapter> adapter_;
	std::string namespace_;
};

TEST_F(ControlApiAdapterTest, AdapterSetPauseRoundTrip)
{
	RpcTestClient<mujoco_nexus::dds::SetPauseRequestPubSubType, mujoco_nexus::dds::SetPauseReplyPubSubType> client(
	    *client_participant_, namespace_ + "set_pause");
	ASSERT_TRUE(client.WaitForServer(kCallTimeout)) << "no set_pause server on " << namespace_;
	ASSERT_TRUE(HandleGetSimInfo(core()).info.paused) << "the harness starts paused";

	mujoco_nexus::dds::SetPauseRequest request;
	request.paused(false);
	const auto unpause = client.Call(request, kCallTimeout);
	ASSERT_TRUE(unpause.has_value()) << "no reply to set_pause";
	EXPECT_TRUE(unpause->success());
	EXPECT_EQ(unpause->header().requester_id(), client.requester_id());
	EXPECT_EQ(unpause->header().sequence_number(), client.last_sequence_number());
	EXPECT_FALSE(HandleGetSimInfo(core()).info.paused) << "the host did not unpause";

	request.paused(true);
	const auto pause = client.Call(request, kCallTimeout);
	ASSERT_TRUE(pause.has_value()) << "no reply to set_pause";
	EXPECT_TRUE(pause->success());
	EXPECT_TRUE(WaitForPaused(true)) << "the host did not pause";
}

TEST_F(ControlApiAdapterTest, AdapterGetSimInfoRoundTrip)
{
	RpcTestClient<mujoco_nexus::dds::GetSimInfoRequestPubSubType, mujoco_nexus::dds::GetSimInfoReplyPubSubType> client(
	    *client_participant_, namespace_ + "get_sim_info");
	ASSERT_TRUE(client.WaitForServer(kCallTimeout)) << "no get_sim_info server on " << namespace_;

	const auto reply = client.Call(mujoco_nexus::dds::GetSimInfoRequest(), kCallTimeout);
	ASSERT_TRUE(reply.has_value()) << "no reply to get_sim_info";
	const auto expected = HandleGetSimInfo(core());
	ASSERT_TRUE(expected.success) << expected.message;
	const auto &state = reply->state();
	EXPECT_TRUE(state.model_valid());
	EXPECT_TRUE(state.paused());
	EXPECT_EQ(state.model_path(), expected.info.model_path);
	EXPECT_EQ(state.load_count(), expected.info.load_count);
	EXPECT_EQ(state.loading_state().value(), expected.info.loading_state);
	EXPECT_EQ(state.loading_state().description(), expected.info.loading_description);
	EXPECT_FLOAT_EQ(state.rt_setting(), expected.info.rt_setting);
}

TEST_F(ControlApiAdapterTest, AdapterRuntimeOptionsApplyIsOneTransaction)
{
	using mujoco_nexus::dds::ApplyRuntimeOptionsReplyPubSubType;
	using mujoco_nexus::dds::ApplyRuntimeOptionsRequestPubSubType;
	using mujoco_nexus::dds::GetRuntimeOptionsReplyPubSubType;
	using mujoco_nexus::dds::GetRuntimeOptionsRequestPubSubType;
	RpcTestClient<ApplyRuntimeOptionsRequestPubSubType, ApplyRuntimeOptionsReplyPubSubType> apply(
	    *client_participant_, namespace_ + "apply_runtime_options");
	RpcTestClient<GetRuntimeOptionsRequestPubSubType, GetRuntimeOptionsReplyPubSubType> get(
	    *client_participant_, namespace_ + "get_runtime_options");
	ASSERT_TRUE(apply.WaitForServer(kCallTimeout));
	ASSERT_TRUE(get.WaitForServer(kCallTimeout));

	const auto before = get.Call(mujoco_nexus::dds::GetRuntimeOptionsRequest(), kCallTimeout);
	ASSERT_TRUE(before.has_value());
	ASSERT_TRUE(before->ok()) << before->message();

	mujoco_nexus::dds::ApplyRuntimeOptionsRequest request;
	request.patch().timestep(0.004);
	request.patch().gravity(std::array<double, 3>{ 0.0, 0.0, -3.71 });
	request.patch().contact_disabled(true);
	const auto applied = apply.Call(request, kCallTimeout);
	ASSERT_TRUE(applied.has_value());
	ASSERT_TRUE(applied->ok()) << applied->field() << ": " << applied->message();
	ASSERT_TRUE(applied->effective().has_value());
	EXPECT_DOUBLE_EQ(applied->effective()->timestep(), 0.004);
	EXPECT_DOUBLE_EQ(applied->effective()->gravity()[2], -3.71);
	EXPECT_TRUE(applied->effective()->contact_disabled());
	EXPECT_EQ(applied->epoch(), before->epoch() + 1);

	// A rejected member leaves every option, and the epoch, as they were.
	mujoco_nexus::dds::ApplyRuntimeOptionsRequest invalid;
	invalid.patch().timestep(-1.0);
	invalid.patch().iterations(7);
	const auto rejected = apply.Call(invalid, kCallTimeout);
	ASSERT_TRUE(rejected.has_value());
	EXPECT_FALSE(rejected->ok());
	EXPECT_EQ(rejected->field(), "timestep");
	EXPECT_EQ(rejected->epoch(), applied->epoch());

	const auto after = get.Call(mujoco_nexus::dds::GetRuntimeOptionsRequest(), kCallTimeout);
	ASSERT_TRUE(after.has_value());
	ASSERT_TRUE(after->ok() && after->effective().has_value()) << after->message();
	EXPECT_DOUBLE_EQ(after->effective()->timestep(), 0.004);
	EXPECT_EQ(after->effective()->iterations(), before->effective()->iterations());
	EXPECT_EQ(after->epoch(), applied->epoch());
}

class ControlApiAdapterEvalTest : public ControlApiAdapterTest
{
protected:
	static constexpr const char *kAdminHash = "secret";

	StudioHostHarnessOptions HarnessOptions() const override
	{
		auto options       = ControlApiAdapterTest::HarnessOptions();
		options.eval_mode  = true;
		options.admin_hash = kAdminHash;
		return options;
	}
};

TEST_F(ControlApiAdapterEvalTest, AdapterApplyRuntimeOptionsEvalGate)
{
	using mujoco_nexus::dds::ApplyRuntimeOptionsReplyPubSubType;
	using mujoco_nexus::dds::ApplyRuntimeOptionsRequestPubSubType;
	using mujoco_nexus::dds::GetRuntimeOptionsReplyPubSubType;
	using mujoco_nexus::dds::GetRuntimeOptionsRequestPubSubType;
	RpcTestClient<ApplyRuntimeOptionsRequestPubSubType, ApplyRuntimeOptionsReplyPubSubType> apply(
	    *client_participant_, namespace_ + "apply_runtime_options");
	RpcTestClient<GetRuntimeOptionsRequestPubSubType, GetRuntimeOptionsReplyPubSubType> get(
	    *client_participant_, namespace_ + "get_runtime_options");
	ASSERT_TRUE(apply.WaitForServer(kCallTimeout));
	ASSERT_TRUE(get.WaitForServer(kCallTimeout));
	ASSERT_TRUE(core().eval_mode());

	const auto before = get.Call(mujoco_nexus::dds::GetRuntimeOptionsRequest(), kCallTimeout);
	ASSERT_TRUE(before.has_value());
	ASSERT_TRUE(before->ok() && before->effective().has_value()) << before->message();

	mujoco_nexus::dds::ApplyRuntimeOptionsRequest request;
	request.patch().timestep(0.004);
	request.admin_hash("wrong");
	const auto refused = apply.Call(request, kCallTimeout);
	ASSERT_TRUE(refused.has_value());
	EXPECT_FALSE(refused->ok());

	const auto unchanged = get.Call(mujoco_nexus::dds::GetRuntimeOptionsRequest(), kCallTimeout);
	ASSERT_TRUE(unchanged.has_value());
	ASSERT_TRUE(unchanged->ok() && unchanged->effective().has_value()) << unchanged->message();
	EXPECT_EQ(unchanged->epoch(), before->epoch()) << "a wrong admin_hash moved the epoch";
	EXPECT_DOUBLE_EQ(unchanged->effective()->timestep(), before->effective()->timestep());

	request.admin_hash(kAdminHash);
	const auto applied = apply.Call(request, kCallTimeout);
	ASSERT_TRUE(applied.has_value());
	ASSERT_TRUE(applied->ok()) << applied->field() << ": " << applied->message();
	EXPECT_EQ(applied->epoch(), before->epoch() + 1);
	ASSERT_TRUE(applied->effective().has_value());
	EXPECT_DOUBLE_EQ(applied->effective()->timestep(), 0.004);
}

TEST_F(ControlApiAdapterTest, AdapterServesTheInScopeControlApi)
{
	const std::vector<std::string> expected = {
		"set_pause",
		"reset",
		"shutdown",
		"reload",
		"reload_world",
		"set_rt_factor",
		"load_initial_joint_states",
		"set_gravity",
		"get_gravity",
		"set_body_state",
		"get_body_state",
		"set_geom_properties",
		"get_geom_properties",
		"set_eq_constraint_parameters",
		"get_eq_constraint_parameters",
		"get_sim_info",
		"get_loading_request_state",
		"get_plugin_stats",
		"get_runtime_options",
		"apply_runtime_options",
		"attach_model",
		"detach_body",
		"step/goal",
		"step/result",
		"step/cancel",
	};
	EXPECT_EQ(adapter_->ServiceNames(), expected);
}

// --- step action ---

using GoalId = std::array<std::uint8_t, 16>;

GoalId NewGoalId()
{
	static std::uint8_t next = 0;
	GoalId id{};
	id[0]  = ++next;
	id[15] = static_cast<std::uint8_t>(getpid());
	return id;
}

// The step action as a DDS client drives it: goal, result and cancel calls plus the feedback topic.
class StepClient
{
public:
	StepClient(fdds::DomainParticipant &participant, const std::string &topic_namespace)
	    : goal_(participant, topic_namespace + "step/goal")
	    , result_(participant, topic_namespace + "step/result")
	    , cancel_(participant, topic_namespace + "step/cancel")
	    , feedback_(participant, topic_namespace + "step/feedback")
	{
	}

	bool WaitForServer()
	{
		return goal_.WaitForServer(kCallTimeout) && result_.WaitForServer(kCallTimeout) &&
		       cancel_.WaitForServer(kCallTimeout) && feedback_.WaitForWriter(kCallTimeout);
	}

	std::optional<mujoco_nexus::dds::StepGoalReply> Goal(const GoalId &id, std::uint16_t num_steps)
	{
		mujoco_nexus::dds::StepGoalRequest request;
		request.goal_id(id);
		request.num_steps(num_steps);
		return goal_.Call(request, kCallTimeout);
	}

	/// Waits for the goal to end, as the result call answers only then.
	std::optional<mujoco_nexus::dds::StepResultReply> Result(const GoalId &id)
	{
		mujoco_nexus::dds::StepResultRequest request;
		request.goal_id(id);
		return result_.Call(request, 30s);
	}

	std::optional<mujoco_nexus::dds::StepCancelReply> Cancel(const GoalId &id)
	{
		mujoco_nexus::dds::StepCancelRequest request;
		request.goal_id(id);
		return cancel_.Call(request, kCallTimeout);
	}

	/// The first feedback of goal `id` with fewer than `steps_left` steps left.
	std::optional<mujoco_nexus::dds::StepFeedback> FeedbackBelow(const GoalId &id, unsigned steps_left)
	{
		return feedback_.WaitFor(
		    [&](const mujoco_nexus::dds::StepFeedback &sample) {
			    return sample.goal_id() == id && sample.steps_left() < steps_left;
		    },
		    kCallTimeout);
	}

private:
	RpcTestClient<mujoco_nexus::dds::StepGoalRequestPubSubType, mujoco_nexus::dds::StepGoalReplyPubSubType> goal_;
	RpcTestClient<mujoco_nexus::dds::StepResultRequestPubSubType, mujoco_nexus::dds::StepResultReplyPubSubType> result_;
	RpcTestClient<mujoco_nexus::dds::StepCancelRequestPubSubType, mujoco_nexus::dds::StepCancelReplyPubSubType> cancel_;
	TopicTestReader<mujoco_nexus::dds::StepFeedbackPubSubType> feedback_;
};

// Studio runs one manual step per frame, so this many steps are still pending when the client acts.
constexpr std::uint16_t kLongGoal = 2000;

TEST_F(ControlApiAdapterTest, StepGoalOnlyWhenPaused)
{
	StepClient step(*client_participant_, namespace_);
	ASSERT_TRUE(step.WaitForServer()) << "no step action on " << namespace_;

	ASSERT_TRUE(HandleGetSimInfo(core()).info.paused) << "the harness starts paused";
	const GoalId paused_goal = NewGoalId();
	const auto accepted      = step.Goal(paused_goal, 5);
	ASSERT_TRUE(accepted.has_value()) << "no reply to the step goal";
	ASSERT_TRUE(accepted->accepted()) << accepted->status_message();
	const auto result = step.Result(paused_goal);
	ASSERT_TRUE(result.has_value()) << "no step result";
	EXPECT_TRUE(result->success()) << result->status_message();
	EXPECT_EQ(result->steps_left(), 0u);
	EXPECT_TRUE(step.FeedbackBelow(paused_goal, 1).has_value()) << "no feedback with no steps left";
	EXPECT_TRUE(HandleGetSimInfo(core()).info.paused) << "stepping must leave the simulation paused";

	const auto unpaused = SetPause(false);
	ASSERT_TRUE(unpaused.has_value() && unpaused->success());
	const GoalId running_goal = NewGoalId();
	const auto refused        = step.Goal(running_goal, 5);
	ASSERT_TRUE(refused.has_value()) << "no reply to the step goal";
	EXPECT_FALSE(refused->accepted()) << "a running simulation took a step goal";
	EXPECT_FALSE(refused->status_message().empty());
	const auto refused_result = step.Result(running_goal);
	ASSERT_TRUE(refused_result.has_value());
	EXPECT_FALSE(refused_result->success()) << "a refused goal has a successful result";
}

TEST_F(ControlApiAdapterTest, StepSecondGoalRefusedWhileOneRuns)
{
	StepClient step(*client_participant_, namespace_);
	ASSERT_TRUE(step.WaitForServer()) << "no step action on " << namespace_;

	const GoalId first = NewGoalId();
	const auto running = step.Goal(first, kLongGoal);
	ASSERT_TRUE(running.has_value() && running->accepted());
	const auto second = step.Goal(NewGoalId(), 5);
	ASSERT_TRUE(second.has_value());
	EXPECT_FALSE(second->accepted()) << "two step goals ran at once";
	const auto reused = step.Goal(first, 5);
	ASSERT_TRUE(reused.has_value());
	EXPECT_FALSE(reused->accepted()) << "a goal_id was taken twice";

	const auto canceled = step.Cancel(first);
	ASSERT_TRUE(canceled.has_value() && canceled->canceled());
	const auto result = step.Result(first);
	ASSERT_TRUE(result.has_value());
	EXPECT_FALSE(result->success());
}

TEST_F(ControlApiAdapterTest, StepCancelPreempts)
{
	StepClient step(*client_participant_, namespace_);
	ASSERT_TRUE(step.WaitForServer()) << "no step action on " << namespace_;

	// The client's cancel.
	const GoalId canceled_goal = NewGoalId();
	const auto accepted        = step.Goal(canceled_goal, kLongGoal);
	ASSERT_TRUE(accepted.has_value() && accepted->accepted()) << (accepted ? accepted->status_message() : "no reply");
	ASSERT_TRUE(step.FeedbackBelow(canceled_goal, kLongGoal).has_value()) << "the goal made no progress";
	const auto canceled = step.Cancel(canceled_goal);
	ASSERT_TRUE(canceled.has_value()) << "no reply to the cancel";
	EXPECT_TRUE(canceled->canceled());
	const auto result = step.Result(canceled_goal);
	ASSERT_TRUE(result.has_value()) << "no step result after the cancel";
	EXPECT_FALSE(result->success()) << "a canceled goal reported success";
	EXPECT_GT(result->steps_left(), 0u);
	EXPECT_FALSE(result->status_message().empty());
	const auto again = step.Cancel(canceled_goal);
	ASSERT_TRUE(again.has_value());
	EXPECT_FALSE(again->canceled()) << "an ended goal was canceled again";
	const auto unknown = step.Cancel(NewGoalId());
	ASSERT_TRUE(unknown.has_value());
	EXPECT_FALSE(unknown->canceled()) << "an unknown goal was canceled";

	// Unpause preempts too, as on ROS.
	const GoalId preempted_goal = NewGoalId();
	const auto next             = step.Goal(preempted_goal, kLongGoal);
	ASSERT_TRUE(next.has_value() && next->accepted()) << (next ? next->status_message() : "no reply");
	ASSERT_TRUE(step.FeedbackBelow(preempted_goal, kLongGoal).has_value()) << "the goal made no progress";
	const auto unpaused = SetPause(false);
	ASSERT_TRUE(unpaused.has_value() && unpaused->success());
	const auto preempted = step.Result(preempted_goal);
	ASSERT_TRUE(preempted.has_value()) << "no step result after the unpause";
	EXPECT_FALSE(preempted->success()) << "an unpause did not preempt the goal";
	EXPECT_GT(preempted->steps_left(), 0u);
}

// --- admin hash matrix: Shutdown, Reset and SetPause carry the request hash into the Core's gate ---

TEST_F(ControlApiAdapterEvalTest, DdsShutdownRefusedBadHashInEval)
{
	for (const std::string hash : { "wrong", "" }) {
		const auto refused = Shutdown(hash);
		ASSERT_TRUE(refused.has_value()) << "no reply to shutdown with hash '" << hash << "'";
		EXPECT_FALSE(refused->success()) << "eval mode shut down on hash '" << hash << "'";
		EXPECT_FALSE(refused->status_message().empty());
	}
	std::this_thread::sleep_for(300ms);
	ASSERT_TRUE(harness_.ready()) << "a refused shutdown ended the host";
	ASSERT_TRUE(HandleGetSimInfo(core()).success);

	// The right hash goes through, so the refusals above came from the hash.
	const auto accepted = Shutdown(kAdminHash);
	ASSERT_TRUE(accepted.has_value());
	EXPECT_TRUE(accepted->success()) << accepted->status_message();
	EXPECT_TRUE(WaitForHostExit(kCallTimeout)) << "the host did not shut down";
}

TEST_F(ControlApiAdapterTest, DdsShutdownEmptyHashOkWhenNotEval)
{
	ASSERT_FALSE(core().eval_mode());
	const auto accepted = Shutdown("");
	ASSERT_TRUE(accepted.has_value()) << "no reply to shutdown";
	EXPECT_TRUE(accepted->success()) << accepted->status_message();
	EXPECT_TRUE(WaitForHostExit(kCallTimeout)) << "the host did not shut down";
}

TEST_F(ControlApiAdapterEvalTest, DdsResetRefusedBadHashInEval)
{
	for (const std::string hash : { "wrong", "" }) {
		const auto refused = Reset(hash);
		ASSERT_TRUE(refused.has_value()) << "no reply to reset with hash '" << hash << "'";
		EXPECT_FALSE(refused->success()) << "eval mode reset on hash '" << hash << "'";
		EXPECT_FALSE(refused->status_message().empty());
	}
	const auto accepted = Reset(kAdminHash);
	ASSERT_TRUE(accepted.has_value());
	EXPECT_TRUE(accepted->success()) << accepted->status_message();
}

TEST_F(ControlApiAdapterTest, DdsResetEmptyHashOkWhenNotEval)
{
	const auto accepted = Reset("");
	ASSERT_TRUE(accepted.has_value()) << "no reply to reset";
	EXPECT_TRUE(accepted->success()) << accepted->status_message();
}

// Only pausing is gated, as on ROS: anyone may let the simulation run, only the admin may stop it.
TEST_F(ControlApiAdapterEvalTest, DdsSetPauseHashGatesPausingInEval)
{
	ASSERT_TRUE(HandleGetSimInfo(core()).info.paused) << "the harness starts paused";
	const auto unpaused = SetPause(false, "");
	ASSERT_TRUE(unpaused.has_value());
	EXPECT_TRUE(unpaused->success()) << "an unpause needs no hash";
	ASSERT_FALSE(HandleGetSimInfo(core()).info.paused);

	for (const std::string hash : { "wrong", "" }) {
		const auto refused = SetPause(true, hash);
		ASSERT_TRUE(refused.has_value()) << "no reply to set_pause with hash '" << hash << "'";
		EXPECT_FALSE(refused->success()) << "eval mode paused on hash '" << hash << "'";
		EXPECT_FALSE(HandleGetSimInfo(core()).info.paused) << "a refused pause paused the host";
	}
	const auto paused = SetPause(true, kAdminHash);
	ASSERT_TRUE(paused.has_value());
	EXPECT_TRUE(paused->success());
	EXPECT_TRUE(WaitForPaused(true));
}

TEST_F(ControlApiAdapterTest, DdsSetPauseEmptyHashOkWhenNotEval)
{
	const auto unpaused = SetPause(false, "");
	ASSERT_TRUE(unpaused.has_value() && unpaused->success());
	const auto paused = SetPause(true, "");
	ASSERT_TRUE(paused.has_value());
	EXPECT_TRUE(paused->success());
	EXPECT_TRUE(WaitForPaused(true));
}

// --- attach / detach ---

constexpr char kSphereXml[] = R"(<mujoco><worldbody>
<body name="dds_sphere" pos="0 0 2"><freejoint/><geom name="dds_sphere_geom" type="sphere" size="0.1"/></body>
</worldbody></mujoco>)";

std::optional<mujoco_nexus::dds::GetBodyStateReply>
GetBodyState(RpcTestClient<mujoco_nexus::dds::GetBodyStateRequestPubSubType,
                           mujoco_nexus::dds::GetBodyStateReplyPubSubType> &client,
             const std::string &name)
{
	mujoco_nexus::dds::GetBodyStateRequest request;
	request.name(name);
	return client.Call(request, kCallTimeout);
}

TEST_F(ControlApiAdapterTest, AttachModelRoundTrip)
{
	RpcTestClient<mujoco_nexus::dds::AttachModelRequestPubSubType, mujoco_nexus::dds::AttachModelReplyPubSubType> attach(
	    *client_participant_, namespace_ + "attach_model");
	RpcTestClient<mujoco_nexus::dds::DetachBodyRequestPubSubType, mujoco_nexus::dds::DetachBodyReplyPubSubType> detach(
	    *client_participant_, namespace_ + "detach_body");
	RpcTestClient<mujoco_nexus::dds::GetBodyStateRequestPubSubType, mujoco_nexus::dds::GetBodyStateReplyPubSubType> body(
	    *client_participant_, namespace_ + "get_body_state");
	ASSERT_TRUE(attach.WaitForServer(kCallTimeout)) << "no attach_model server on " << namespace_;
	ASSERT_TRUE(detach.WaitForServer(kCallTimeout)) << "no detach_body server on " << namespace_;
	ASSERT_TRUE(body.WaitForServer(kCallTimeout));

	mujoco_nexus::dds::AttachModelRequest request;
	request.parent_name("world");
	request.mjcf(kSphereXml);
	const auto attached = attach.Call(request, kCallTimeout);
	ASSERT_TRUE(attached.has_value()) << "no reply to attach_model";
	ASSERT_TRUE(attached->success()) << attached->status_message();
	const std::string name = attached->attached_body_name();
	ASSERT_FALSE(name.empty());
	const auto present = GetBodyState(body, name);
	ASSERT_TRUE(present.has_value());
	EXPECT_TRUE(present->success()) << "the attached body " << name << " is not in the model";

	mujoco_nexus::dds::DetachBodyRequest detach_request;
	detach_request.body_name(name);
	const auto detached = detach.Call(detach_request, kCallTimeout);
	ASSERT_TRUE(detached.has_value()) << "no reply to detach_body";
	EXPECT_TRUE(detached->success()) << detached->status_message();
	const auto gone = GetBodyState(body, name);
	ASSERT_TRUE(gone.has_value());
	EXPECT_FALSE(gone->success()) << "the detached body " << name << " is still in the model";

	// The gate's payload rules hold on DDS too.
	mujoco_nexus::dds::AttachModelRequest both = request;
	both.model_path("/tmp/model.xml");
	const auto refused = attach.Call(both, kCallTimeout);
	ASSERT_TRUE(refused.has_value());
	EXPECT_FALSE(refused->success()) << "both an MJCF string and a path were taken";
	EXPECT_FALSE(refused->status_message().empty());
	const auto missing = detach.Call(detach_request, kCallTimeout);
	ASSERT_TRUE(missing.has_value());
	EXPECT_FALSE(missing->success()) << "a body that is gone was detached";
}

// --- payload conversions: every DDS field lands in its own Core field, and comes back the same way ---

TEST_F(ControlApiAdapterTest, BodyStateRoundTripKeepsEveryField)
{
	RpcTestClient<mujoco_nexus::dds::AttachModelRequestPubSubType, mujoco_nexus::dds::AttachModelReplyPubSubType> attach(
	    *client_participant_, namespace_ + "attach_model");
	RpcTestClient<mujoco_nexus::dds::SetBodyStateRequestPubSubType, mujoco_nexus::dds::SetBodyStateReplyPubSubType> set(
	    *client_participant_, namespace_ + "set_body_state");
	RpcTestClient<mujoco_nexus::dds::GetBodyStateRequestPubSubType, mujoco_nexus::dds::GetBodyStateReplyPubSubType> get(
	    *client_participant_, namespace_ + "get_body_state");
	ASSERT_TRUE(attach.WaitForServer(kCallTimeout));
	ASSERT_TRUE(set.WaitForServer(kCallTimeout));
	ASSERT_TRUE(get.WaitForServer(kCallTimeout));

	mujoco_nexus::dds::AttachModelRequest attach_request;
	attach_request.parent_name("world");
	attach_request.mjcf(kSphereXml);
	const auto attached = attach.Call(attach_request, kCallTimeout);
	ASSERT_TRUE(attached.has_value() && attached->success()) << (attached ? attached->status_message() : "no reply");
	const std::string name = attached->attached_body_name();

	// Every component differs, so a swapped quaternion order or twist member cannot round-trip by accident.
	const double norm = std::sqrt(30.0);
	const std::array<double, 4> quat_xyzw{ 1.0 / norm, 2.0 / norm, 3.0 / norm, 4.0 / norm };
	const std::array<double, 3> position{ 0.25, -0.5, 1.75 };
	const std::array<double, 6> twist{ 0.1, -0.2, 0.3, -0.4, 0.5, -0.6 };
	mujoco_nexus::dds::SetBodyStateRequest request;
	request.state().name(name);
	request.state().pose().position().x(position[0]);
	request.state().pose().position().y(position[1]);
	request.state().pose().position().z(position[2]);
	request.state().pose().orientation().x(quat_xyzw[0]);
	request.state().pose().orientation().y(quat_xyzw[1]);
	request.state().pose().orientation().z(quat_xyzw[2]);
	request.state().pose().orientation().w(quat_xyzw[3]);
	request.state().twist().linear().x(twist[0]);
	request.state().twist().linear().y(twist[1]);
	request.state().twist().linear().z(twist[2]);
	request.state().twist().angular().x(twist[3]);
	request.state().twist().angular().y(twist[4]);
	request.state().twist().angular().z(twist[5]);
	request.state().mass(2.5f);
	request.set_pose(true);
	request.set_twist(true);
	request.set_mass(true);
	const auto applied = set.Call(request, kCallTimeout);
	ASSERT_TRUE(applied.has_value()) << "no reply to set_body_state";
	ASSERT_TRUE(applied->success()) << applied->status_message();

	const auto reply = GetBodyState(get, name);
	ASSERT_TRUE(reply.has_value()) << "no reply to get_body_state";
	ASSERT_TRUE(reply->success()) << reply->status_message();
	const auto &state = reply->state();
	EXPECT_EQ(state.name(), name);
	constexpr double kTol = 1e-12;
	EXPECT_NEAR(state.pose().position().x(), position[0], kTol);
	EXPECT_NEAR(state.pose().position().y(), position[1], kTol);
	EXPECT_NEAR(state.pose().position().z(), position[2], kTol);
	EXPECT_NEAR(state.pose().orientation().x(), quat_xyzw[0], kTol);
	EXPECT_NEAR(state.pose().orientation().y(), quat_xyzw[1], kTol);
	EXPECT_NEAR(state.pose().orientation().z(), quat_xyzw[2], kTol);
	EXPECT_NEAR(state.pose().orientation().w(), quat_xyzw[3], kTol);
	EXPECT_NEAR(state.twist().linear().x(), twist[0], kTol);
	EXPECT_NEAR(state.twist().linear().y(), twist[1], kTol);
	EXPECT_NEAR(state.twist().linear().z(), twist[2], kTol);
	EXPECT_NEAR(state.twist().angular().x(), twist[3], kTol);
	EXPECT_NEAR(state.twist().angular().y(), twist[4], kTol);
	EXPECT_NEAR(state.twist().angular().z(), twist[5], kTol);
	EXPECT_FLOAT_EQ(state.mass(), 2.5f);
}

TEST_F(ControlApiAdapterTest, GravityRoundTripKeepsEveryAxis)
{
	mujoco_nexus::dds::SetGravityRequest request;
	request.gravity(std::array<double, 3>{ 0.125, -0.25, -3.71 });
	const auto applied =
	    CallOnce<mujoco_nexus::dds::SetGravityRequestPubSubType, mujoco_nexus::dds::SetGravityReplyPubSubType>(
	        "set_gravity", request);
	ASSERT_TRUE(applied.has_value()) << "no reply to set_gravity";
	ASSERT_TRUE(applied->success()) << applied->status_message();

	const auto reply =
	    CallOnce<mujoco_nexus::dds::GetGravityRequestPubSubType, mujoco_nexus::dds::GetGravityReplyPubSubType>(
	        "get_gravity", mujoco_nexus::dds::GetGravityRequest());
	ASSERT_TRUE(reply.has_value()) << "no reply to get_gravity";
	ASSERT_TRUE(reply->success()) << reply->status_message();
	EXPECT_DOUBLE_EQ(reply->gravity()[0], 0.125);
	EXPECT_DOUBLE_EQ(reply->gravity()[1], -0.25);
	EXPECT_DOUBLE_EQ(reply->gravity()[2], -3.71);
}

TEST_F(ControlApiAdapterEvalTest, AttachDetachRefusedBadHashInEval)
{
	mujoco_nexus::dds::AttachModelRequest attach;
	attach.parent_name("world");
	attach.mjcf(kSphereXml);
	attach.admin_hash("wrong");
	const auto refused =
	    CallOnce<mujoco_nexus::dds::AttachModelRequestPubSubType, mujoco_nexus::dds::AttachModelReplyPubSubType>(
	        "attach_model", attach);
	ASSERT_TRUE(refused.has_value());
	EXPECT_FALSE(refused->success()) << "eval mode attached on a wrong hash";

	attach.admin_hash(kAdminHash);
	const auto attached =
	    CallOnce<mujoco_nexus::dds::AttachModelRequestPubSubType, mujoco_nexus::dds::AttachModelReplyPubSubType>(
	        "attach_model", attach);
	ASSERT_TRUE(attached.has_value());
	ASSERT_TRUE(attached->success()) << attached->status_message();

	mujoco_nexus::dds::DetachBodyRequest detach;
	detach.body_name(attached->attached_body_name());
	detach.admin_hash("wrong");
	const auto kept =
	    CallOnce<mujoco_nexus::dds::DetachBodyRequestPubSubType, mujoco_nexus::dds::DetachBodyReplyPubSubType>(
	        "detach_body", detach);
	ASSERT_TRUE(kept.has_value());
	EXPECT_FALSE(kept->success()) << "eval mode detached on a wrong hash";
	detach.admin_hash(kAdminHash);
	const auto detached =
	    CallOnce<mujoco_nexus::dds::DetachBodyRequestPubSubType, mujoco_nexus::dds::DetachBodyReplyPubSubType>(
	        "detach_body", detach);
	ASSERT_TRUE(detached.has_value());
	EXPECT_TRUE(detached->success()) << detached->status_message();
}

} // namespace
