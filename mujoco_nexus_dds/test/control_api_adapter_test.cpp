// The DDS Control API adapter against a live Studio host in this process: a plain FastDDS client on its own
// participant drives the host through request/reply topics only.

#include <mujoco_nexus/dds/control_api_adapter.hpp>
#include <mujoco_nexus/middleware/middleware_core.hpp>
#include <mujoco_nexus/studio/control_api_service.hpp>
#include <mujoco_nexus/studio/studio_host_harness.hpp>

#include <mujoco_nexus_dds_msgs/ControlPubSubTypes.hpp>
#include <mujoco_nexus_dds_msgs/RuntimeOptionsPubSubTypes.hpp>

#include "rpc_test_client.hpp"

#include <fastdds/dds/domain/DomainParticipantFactory.hpp>

#include <gtest/gtest.h>

#include <unistd.h>

#include <array>
#include <chrono>
#include <cstdlib>
#include <memory>
#include <string>
#include <vector>

namespace {

namespace fdds = eprosima::fastdds::dds;
using mujoco_nexus::dds::ControlApiAdapter;
using mujoco_nexus::dds::ControlApiAdapterOptions;
using mujoco_nexus::dds::testing::RpcTestClient;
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
	EXPECT_TRUE(HandleGetSimInfo(core()).info.paused) << "the host did not pause";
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
	};
	EXPECT_EQ(adapter_->ServiceNames(), expected);
}

} // namespace
