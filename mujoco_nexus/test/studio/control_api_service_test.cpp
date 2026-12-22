// The simulation ROS service bodies against a real MiddlewareCore over the fake control backend: each is a thin wrap
// of one Core seam, so what is checked here is the dispatch, the orientation conversion, the admin hash gate and that
// every refusal comes back as success=false with a reason. The behavior behind the seams is covered on a real Studio
// host in studio_ros_api_test.

#include <gtest/gtest.h>

#include <mujoco_nexus/middleware/middleware_core.hpp>
#include <mujoco_nexus/studio/control_api_service.hpp>

#include "middleware_fakes.hpp"

#include <unistd.h>

#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <future>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace mujoco_nexus::studio {
namespace {

namespace fs = std::filesystem;
using middleware::MiddlewareCore;
using middleware::test_support::FakeControlBackend;

bool Contains(const std::string &text, const std::string &part)
{
	return text.find(part) != std::string::npos;
}

// --- pause, reset, shutdown ---

TEST(RosApiService, SetPauseDispatchesToHost)
{
	FakeControlBackend backend;
	MiddlewareCore core(backend);

	const auto result = HandleSetPause(core, true, backend.admin_hash);

	EXPECT_TRUE(result.success) << result.message;
	EXPECT_FALSE(backend.running);
}

TEST(RosApiService, SetPauseRefusesBadAdminHash)
{
	FakeControlBackend backend;
	MiddlewareCore core(backend);

	const auto result = HandleSetPause(core, true, "wrong");

	EXPECT_FALSE(result.success);
	EXPECT_FALSE(result.message.empty());
	EXPECT_TRUE(backend.running) << "a refused pause must not pause";
}

TEST(RosApiService, ResetRequestsResetFromHost)
{
	FakeControlBackend backend;
	MiddlewareCore core(backend);

	const auto result = HandleReset(core);

	EXPECT_TRUE(result.success) << result.message;
	EXPECT_EQ(backend.reset_requests, 1);
}

TEST(RosApiService, ResetReportsHostRefusal)
{
	FakeControlBackend backend;
	backend.reject_reset_reload = true;
	MiddlewareCore core(backend);

	const auto result = HandleReset(core);

	EXPECT_FALSE(result.success);
	EXPECT_FALSE(result.message.empty());
}

TEST(RosApiService, ResetIsRefusedInEvalModeWhereNoHashCanBeSent)
{
	FakeControlBackend backend;
	backend.eval_mode = true;
	MiddlewareCore core(backend);

	const auto result = HandleReset(core);

	EXPECT_FALSE(result.success);
	EXPECT_TRUE(Contains(result.message, "admin_hash")) << result.message;
	EXPECT_EQ(backend.reset_requests, 0);
}

TEST(RosApiService, ShutdownRequestsShutdownFromHost)
{
	FakeControlBackend backend;
	backend.admin_hash = "";
	MiddlewareCore core(backend);

	const auto result = HandleShutdown(core);

	EXPECT_TRUE(result.success) << result.message;
	EXPECT_EQ(backend.shutdown_calls, 1);
}

TEST(RosApiService, ShutdownIsRefusedInEvalMode)
{
	FakeControlBackend backend; // a configured hash an Empty request cannot carry
	backend.eval_mode = true;
	MiddlewareCore core(backend);

	const auto result = HandleShutdown(core);

	EXPECT_FALSE(result.success);
	EXPECT_EQ(backend.shutdown_calls, 0);
}

TEST(RosApiService, HashedResetAndShutdownPassTheEvalGateOnlyWithTheRightHash)
{
	FakeControlBackend backend;
	backend.eval_mode = true;
	MiddlewareCore core(backend);

	EXPECT_FALSE(HandleReset(core, "wrong").success);
	EXPECT_FALSE(HandleReset(core, "").success);
	EXPECT_FALSE(HandleShutdown(core, "wrong").success);
	EXPECT_EQ(backend.reset_requests, 0);
	EXPECT_EQ(backend.shutdown_calls, 0);

	EXPECT_TRUE(HandleReset(core, backend.admin_hash).success);
	EXPECT_TRUE(HandleShutdown(core, backend.admin_hash).success);
	EXPECT_EQ(backend.reset_requests, 1);
	EXPECT_EQ(backend.shutdown_calls, 1);
}

TEST(RosApiService, HashedResetAcceptsAnEmptyHashOutsideEvalMode)
{
	FakeControlBackend backend;
	MiddlewareCore core(backend);

	const auto result = HandleReset(core, "");

	EXPECT_TRUE(result.success) << result.message;
	EXPECT_EQ(backend.reset_requests, 1);
}

// --- reload ---

TEST(RosApiService, ReloadEmptyCallsRequestReload)
{
	FakeControlBackend backend;
	MiddlewareCore core(backend);

	const auto result = HandleReload(core, "", backend.admin_hash);

	EXPECT_TRUE(result.success) << result.message;
	EXPECT_EQ(backend.reload_requests, 1);
	EXPECT_EQ(backend.model_load_calls, 0) << "an empty model is a stock reload, never a load";
}

TEST(RosApiService, ReloadNonEmptyUsesStringOrPathLoad)
{
	FakeControlBackend backend;
	MiddlewareCore core(backend);

	const auto string_load = HandleReload(core, "<mujoco/>", backend.admin_hash);
	EXPECT_TRUE(string_load.success) << string_load.message;
	EXPECT_EQ(backend.last_model_load, "<mujoco/>");

	const auto path_load = HandleReload(core, "/m.xml", backend.admin_hash);
	EXPECT_TRUE(path_load.success) << path_load.message;
	EXPECT_EQ(backend.last_model_load, "/m.xml");

	EXPECT_EQ(backend.model_load_calls, 2);
	EXPECT_EQ(backend.reload_requests, 0) << "a model to load is not a stock reload";
}

TEST(RosApiService, ReloadReportsLoadFailureWithItsReason)
{
	FakeControlBackend backend;
	backend.load_ok    = false;
	backend.load_error = "XML Error: bad element";
	MiddlewareCore core(backend);

	const auto result = HandleReload(core, "<mujoco/>", backend.admin_hash);

	EXPECT_FALSE(result.success);
	EXPECT_EQ(result.message, "XML Error: bad element");
}

TEST(RosApiService, ReloadReportsTooLongModelAndAHostThatBusy)
{
	FakeControlBackend backend;
	MiddlewareCore core(backend);

	const auto too_long = HandleReload(core, "<mujoco model='far too long for the fake'/>", backend.admin_hash);
	EXPECT_FALSE(too_long.success);
	EXPECT_FALSE(too_long.message.empty());
	EXPECT_EQ(backend.model_load_calls, 0);

	backend.throw_on_model_load = true;
	const auto busy             = HandleReload(core, "<mujoco/>", backend.admin_hash);
	EXPECT_FALSE(busy.success);
	EXPECT_EQ(busy.message, "A model load is already in flight");
}

TEST(RosApiService, ReloadReportsHostRefusalOfStockReload)
{
	FakeControlBackend backend;
	backend.reject_reset_reload = true;
	MiddlewareCore core(backend);

	const auto result = HandleReload(core, "", backend.admin_hash);

	EXPECT_FALSE(result.success);
	EXPECT_FALSE(result.message.empty());
}

TEST(RosApiService, ReloadRefusesBadAdminHashInEvalMode)
{
	FakeControlBackend backend;
	backend.eval_mode = true;
	MiddlewareCore core(backend);

	const auto empty     = HandleReload(core, "", "wrong");
	const auto non_empty = HandleReload(core, "<mujoco/>", "wrong");

	EXPECT_FALSE(empty.success);
	EXPECT_FALSE(non_empty.success);
	EXPECT_EQ(backend.reload_requests, 0);
	EXPECT_EQ(backend.model_load_calls, 0);
}

// --- reload_world ---

class RosApiReloadWorld : public ::testing::Test
{
protected:
	void SetUp() override
	{
		static int counter = 0;
		world_             = fs::temp_directory_path() /
		         ("ros_api_world_" + std::to_string(::getpid()) + "_" + std::to_string(counter++) + ".xml");
		std::ofstream(world_) << "<mujoco/>";
	}
	void TearDown() override { fs::remove(world_); }

	FakeControlBackend backend_;
	MiddlewareCore core_{ backend_ };
	fs::path world_;
};

TEST_F(RosApiReloadWorld, EmptyRebuildsTheSessionsWorld)
{
	const auto result = HandleReloadWorld(core_, "", backend_.admin_hash, false, {});

	EXPECT_TRUE(result.success) << result.message;
	EXPECT_EQ(backend_.reload_world_requests, 1);
	EXPECT_TRUE(backend_.reload_world_path.empty());
}

TEST_F(RosApiReloadWorld, EmptyWithPoseIsRefusedNotIgnored)
{
	const auto result = HandleReloadWorld(core_, "", backend_.admin_hash, true, {});

	EXPECT_FALSE(result.success);
	EXPECT_TRUE(Contains(result.message, "world")) << result.message;
	EXPECT_EQ(backend_.reload_world_requests, 0);
}

TEST_F(RosApiReloadWorld, PathWithoutPoseUsesTheWorldsSpawnFrame)
{
	const auto result = HandleReloadWorld(core_, world_.string(), backend_.admin_hash, false, {});

	EXPECT_TRUE(result.success) << result.message;
	EXPECT_EQ(backend_.reload_world_path, world_.string());
	EXPECT_FALSE(backend_.reload_world_pose.has_value());
}

TEST_F(RosApiReloadWorld, SetPoseConvertsToCoreOrientation)
{
	Pose pose;
	pose.position    = { 1.0, 2.0, 3.0 };
	pose.orientation = Quaternion::FromXYZW(0.1, 0.2, 0.3, 0.9);

	const auto result = HandleReloadWorld(core_, world_.string(), backend_.admin_hash, true, pose);

	ASSERT_TRUE(result.success) << result.message;
	ASSERT_TRUE(backend_.reload_world_pose.has_value());
	const auto &placed = *backend_.reload_world_pose;
	EXPECT_EQ(placed.pos, (std::array<mjtNum, 3>{ 1.0, 2.0, 3.0 }));
	EXPECT_EQ(placed.quat, (std::array<mjtNum, 4>{ 0.9, 0.1, 0.2, 0.3 })) << "MuJoCo order is w x y z";
}

TEST_F(RosApiReloadWorld, RefusesUnusablePoseBeforeTheHost)
{
	Pose zero_quat;
	zero_quat.orientation = Quaternion::FromXYZW(0, 0, 0, 0);
	Pose not_finite;
	not_finite.position = { std::nan(""), 0, 0 };

	EXPECT_FALSE(HandleReloadWorld(core_, world_.string(), backend_.admin_hash, true, zero_quat).success);
	EXPECT_FALSE(HandleReloadWorld(core_, world_.string(), backend_.admin_hash, true, not_finite).success);
	EXPECT_TRUE(backend_.reload_world_path.empty());
}

TEST_F(RosApiReloadWorld, RefusesWorldThatIsNotAFile)
{
	const auto text    = HandleReloadWorld(core_, "<mujoco/>", backend_.admin_hash, false, {});
	const auto missing = HandleReloadWorld(core_, (world_.string() + ".missing"), backend_.admin_hash, false, {});

	EXPECT_FALSE(text.success);
	EXPECT_TRUE(Contains(text.message, "path")) << text.message;
	EXPECT_FALSE(missing.success);
	EXPECT_TRUE(backend_.reload_world_path.empty());
}

TEST_F(RosApiReloadWorld, RefusesBadAdminHashInEvalMode)
{
	backend_.eval_mode = true;

	const auto result = HandleReloadWorld(core_, world_.string(), "wrong", false, {});

	EXPECT_FALSE(result.success);
	EXPECT_TRUE(backend_.reload_world_path.empty());
}

TEST_F(RosApiReloadWorld, ReportsHostRefusal)
{
	backend_.reject_reset_reload = true;

	const auto result = HandleReloadWorld(core_, world_.string(), backend_.admin_hash, false, {});

	EXPECT_FALSE(result.success);
	EXPECT_FALSE(result.message.empty());
}

// --- real-time factor ---

TEST(RosApiService, SetRtFactorViaControlApi)
{
	FakeControlBackend backend;
	MiddlewareCore core(backend);

	EXPECT_TRUE(HandleSetRealTimeFactor(core, 2.5, backend.admin_hash).success);
	EXPECT_EQ(backend.real_time_factor, 2.5);
	EXPECT_TRUE(HandleSetRealTimeFactor(core, 0.0, backend.admin_hash).success);
	EXPECT_EQ(backend.real_time_factor, 0.0) << "0 is unbound";
}

TEST(RosApiService, SetRtFactorReportsHostRefusalAndKeepsTheFactor)
{
	FakeControlBackend backend;
	backend.reject_real_time_factor = true;
	MiddlewareCore core(backend);

	const auto result = HandleSetRealTimeFactor(core, -1.0, backend.admin_hash);

	EXPECT_FALSE(result.success);
	EXPECT_EQ(result.message, "Real-time factor rejected by the host");
	EXPECT_EQ(result.reason, ServiceOutcome::Reason::kInvalidArgument);
	EXPECT_EQ(backend.real_time_factor, 1.0);
}

TEST(RosApiService, SetRtFactorRefusesBadAdminHashInEvalMode)
{
	FakeControlBackend backend;
	backend.eval_mode = true;
	MiddlewareCore core(backend);

	const auto result = HandleSetRealTimeFactor(core, 3.0, "wrong");

	EXPECT_FALSE(result.success);
	EXPECT_EQ(result.reason, ServiceOutcome::Reason::kUnauthorized);
	EXPECT_EQ(backend.real_time_factor, 1.0) << "a refused request must not reach the host";

	EXPECT_TRUE(HandleSetRealTimeFactor(core, 3.0, backend.admin_hash).success);
	EXPECT_EQ(backend.real_time_factor, 3.0);
}

// --- gravity ---

TEST(RosApiService, GravityRoundTripsThroughRuntimeOptions)
{
	FakeControlBackend backend;
	mj_defaultOption(&backend.option);
	MiddlewareCore core(backend);

	const auto set = HandleSetGravity(core, { 0.0, 0.0, -1.62 }, backend.admin_hash);
	ASSERT_TRUE(set.success) << set.message;

	const auto get = HandleGetGravity(core, backend.admin_hash);
	ASSERT_TRUE(get.success) << get.message;
	EXPECT_EQ(get.gravity, (std::array<double, 3>{ 0.0, 0.0, -1.62 }));
	EXPECT_EQ(backend.option.gravity[2], -1.62);
}

TEST(RosApiService, GravityRefusesBadAdminHashInEvalMode)
{
	FakeControlBackend backend;
	mj_defaultOption(&backend.option);
	backend.eval_mode = true;
	MiddlewareCore core(backend);

	EXPECT_FALSE(HandleSetGravity(core, { 0.0, 0.0, 5.0 }, "wrong").success);
	EXPECT_EQ(backend.option.gravity[2], -9.81);
	EXPECT_FALSE(HandleGetGravity(core, "wrong").success);
}

TEST(RosApiService, GravityRefusesNonFiniteValueAndKeepsOptions)
{
	FakeControlBackend backend;
	mj_defaultOption(&backend.option);
	MiddlewareCore core(backend);

	const auto result = HandleSetGravity(core, { 0.0, std::nan(""), -9.81 }, backend.admin_hash);

	EXPECT_FALSE(result.success);
	EXPECT_FALSE(result.message.empty());
	EXPECT_EQ(backend.option.gravity[1], 0.0);
}

TEST(RosApiService, GravityReportsNoModel)
{
	FakeControlBackend backend;
	backend.has_model = false;
	backend.lifecycle = ModelLifecyclePhase::kLoading;
	MiddlewareCore core(backend);

	EXPECT_FALSE(HandleGetGravity(core, backend.admin_hash).success);
	EXPECT_FALSE(HandleSetGravity(core, { 0, 0, -1 }, backend.admin_hash).success);
}

// --- body, geom, equality constraints: the Core seams need a live model, covered in studio_ros_api_test ---

TEST(RosApiService, BodyStateRefusesBadAdminHashBeforeTheHost)
{
	FakeControlBackend backend;
	backend.eval_mode = true;
	MiddlewareCore core(backend);
	BodyStateRequest request;
	request.name     = "box";
	request.set_mass = true;
	request.mass     = 3.0;

	const auto set = HandleSetBodyState(core, request, "wrong");
	const auto get = HandleGetBodyState(core, "box", "wrong");

	EXPECT_FALSE(set.success);
	EXPECT_TRUE(Contains(set.message, "Unauthorized")) << set.message;
	EXPECT_FALSE(get.success);
	EXPECT_TRUE(Contains(get.message, "Unauthorized")) << get.message;
}

TEST(RosApiService, BodyStateReportsHostWithoutModel)
{
	FakeControlBackend backend;
	MiddlewareCore core(backend);
	BodyStateRequest request;
	request.name     = "box";
	request.set_mass = true;

	const auto result = HandleSetBodyState(core, request, backend.admin_hash);

	EXPECT_FALSE(result.success);
	EXPECT_FALSE(result.message.empty());
}

TEST(RosApiService, BodyStateRefusesFramesItCannotTransform)
{
	FakeControlBackend backend;
	MiddlewareCore core(backend);
	BodyStateRequest pose;
	pose.name       = "box";
	pose.set_pose   = true;
	pose.pose_frame = "base_link";
	BodyStateRequest twist;
	twist.name        = "box";
	twist.set_twist   = true;
	twist.twist_frame = "base_link";

	const auto pose_result  = HandleSetBodyState(core, pose, backend.admin_hash);
	const auto twist_result = HandleSetBodyState(core, twist, backend.admin_hash);

	EXPECT_FALSE(pose_result.success);
	EXPECT_TRUE(Contains(pose_result.message, "base_link")) << pose_result.message;
	EXPECT_FALSE(twist_result.success);
	EXPECT_TRUE(Contains(twist_result.message, "base_link")) << twist_result.message;
}

TEST(RosApiService, GeomPropertiesRefuseBadAdminHashBeforeTheHost)
{
	FakeControlBackend backend;
	backend.eval_mode = true;
	MiddlewareCore core(backend);
	GeomPropertiesRequest request;
	request.name         = "g";
	request.set_friction = true;

	EXPECT_FALSE(HandleSetGeomProperties(core, request, "wrong").success);
	EXPECT_FALSE(HandleGetGeomProperties(core, "g", "wrong").success);
}

TEST(RosApiService, EqConstraintsNameEachFailureAndEmptyRequestFails)
{
	FakeControlBackend backend;
	MiddlewareCore core(backend);
	EqParameters first;
	first.name = "a";
	EqParameters second;
	second.name = "b";

	const auto set = HandleSetEqConstraints(core, { first, second }, backend.admin_hash);
	EXPECT_FALSE(set.success);
	EXPECT_TRUE(Contains(set.message, "'a'")) << set.message;
	EXPECT_TRUE(Contains(set.message, "'b'")) << set.message;

	const auto none = HandleSetEqConstraints(core, {}, backend.admin_hash);
	EXPECT_FALSE(none.success);
	EXPECT_TRUE(Contains(none.message, "No constraints")) << none.message;

	const auto get = HandleGetEqConstraints(core, { "a" }, backend.admin_hash);
	EXPECT_FALSE(get.success);
	EXPECT_TRUE(get.parameters.empty());
}

// The fake has no live model, so a request that reaches the host fails with "no live model": seeing the
// unauthorized reason instead shows the refusal came before any model access, and the edit never started.
TEST(RosApiService, EqConstraintsRefuseBadOrMissingAdminHashBeforeTheHost)
{
	FakeControlBackend backend;
	backend.eval_mode = true;
	MiddlewareCore core(backend);
	EqParameters first;
	first.name = "a";
	EqParameters second;
	second.name = "b";

	for (const char *hash : { "wrong", "" }) {
		const auto set = HandleSetEqConstraints(core, { first, second }, hash);
		EXPECT_FALSE(set.success) << "hash '" << hash << "'";
		EXPECT_TRUE(Contains(set.message, "Unauthorized equality constraint")) << set.message;
		EXPECT_TRUE(Contains(set.message, "'a'")) << set.message;
		EXPECT_TRUE(Contains(set.message, "'b'")) << set.message;
		EXPECT_FALSE(Contains(set.message, "no live model")) << set.message;

		const auto get = HandleGetEqConstraints(core, { "a" }, hash);
		EXPECT_FALSE(get.success) << "hash '" << hash << "'";
		EXPECT_TRUE(Contains(get.message, "Unauthorized equality constraint")) << get.message;
		EXPECT_FALSE(Contains(get.message, "no live model")) << get.message;
		EXPECT_TRUE(get.parameters.empty());
	}

	const auto authorized = HandleSetEqConstraints(core, { first }, backend.admin_hash);
	EXPECT_FALSE(authorized.success);
	EXPECT_TRUE(Contains(authorized.message, "no live model"))
	    << "the right hash reaches the host: " << authorized.message;
}

TEST(RosApiService, EqConstraintsRefuseBadPolycoefLengthBeforeTheHost)
{
	FakeControlBackend backend;
	MiddlewareCore core(backend);
	EqParameters joint;
	joint.name     = "j";
	joint.type     = 2;
	joint.polycoef = { 1, 2, 3, 4, 5, 6 };

	const auto result = HandleSetEqConstraints(core, { joint }, backend.admin_hash);

	EXPECT_FALSE(result.success);
	EXPECT_TRUE(Contains(result.message, "polycoef")) << result.message;
}

// --- snapshots ---

TEST(RosApiService, GetSimInfoMapsHostAndControlState)
{
	FakeControlBackend backend;
	backend.running                                  = false;
	backend.pending_steps                            = 3;
	backend.operational_status                       = 1;
	backend.real_time_factor                         = 2.0;
	backend.host_load_info.model_path                = "/models/arm.xml";
	backend.host_load_info.load_count                = 4;
	backend.host_load_info.measured_real_time_factor = 1.5;
	MiddlewareCore core(backend);

	const auto result = HandleGetSimInfo(core);

	ASSERT_TRUE(result.success) << result.message;
	EXPECT_EQ(result.info.model_path, "/models/arm.xml");
	EXPECT_TRUE(result.info.model_valid);
	EXPECT_EQ(result.info.load_count, 4);
	EXPECT_EQ(result.info.loading_state, 1);
	EXPECT_EQ(result.info.loading_description, "Loading in progress");
	EXPECT_TRUE(result.info.paused);
	EXPECT_EQ(result.info.pending_sim_steps, 3);
	EXPECT_FLOAT_EQ(result.info.rt_measured, 1.5f);
	EXPECT_FLOAT_EQ(result.info.rt_setting, 2.0f);
}

TEST(RosApiService, GetSimInfoReportsNoModelAsInvalid)
{
	FakeControlBackend backend;
	backend.lifecycle = ModelLifecyclePhase::kNoModel;
	MiddlewareCore core(backend);

	const auto result = HandleGetSimInfo(core);

	ASSERT_TRUE(result.success) << result.message;
	EXPECT_FALSE(result.info.model_valid);
}

TEST(RosApiService, GetLoadingStateReportsOperationalStatus)
{
	FakeControlBackend backend;
	MiddlewareCore core(backend);

	backend.operational_status = 0;
	auto result                = HandleGetLoadingState(core);
	EXPECT_TRUE(result.success) << result.message;
	EXPECT_EQ(result.value, 0);
	EXPECT_EQ(result.description, "Simulation is ready");

	backend.operational_status = 1;
	result                     = HandleGetLoadingState(core);
	EXPECT_EQ(result.value, 1);
	EXPECT_EQ(result.description, "Loading in progress");

	backend.operational_status = 2;
	result                     = HandleGetLoadingState(core);
	EXPECT_EQ(result.value, 2);
	EXPECT_EQ(result.description, "Loading issued");
}

struct NoPlugins : IPluginAdapterFactory
{
	std::vector<std::unique_ptr<IPluginAdapter>> CreateAdapters() override { return {}; }
};

TEST(RosApiService, GetPluginStatsNeedsAPluginHost)
{
	FakeControlBackend backend;
	MiddlewareCore core(backend);
	EXPECT_FALSE(HandleGetPluginStats(core).success) << "without a plugin host the request fails, not empty";

	NoPlugins factory;
	core.AttachPluginFactory(factory);
	const auto result = HandleGetPluginStats(core);
	EXPECT_TRUE(result.success) << result.message;
	EXPECT_TRUE(result.stats.empty());
}

// --- initial joint states ---

TEST(RosApiService, LoadInitialJointStatesReportsHostFailure)
{
	FakeControlBackend backend;
	MiddlewareCore core(backend);
	InitialJointStates states;
	states.positions["hinge"] = { 0.25 };

	const auto result = HandleLoadInitialJointStates(core, states);

	EXPECT_FALSE(result.success);
	EXPECT_FALSE(result.message.empty());
}

TEST(RosApiService, LoadInitialJointStatesIsRefusedInEvalMode)
{
	FakeControlBackend backend;
	backend.eval_mode = true;
	MiddlewareCore core(backend);

	const auto result = HandleLoadInitialJointStates(core, {});

	EXPECT_FALSE(result.success);
	EXPECT_TRUE(Contains(result.message, "admin_hash")) << result.message;
}

// --- step ---

TEST(RosApiService, StepRejectsWhenHostDoesNotAdmit)
{
	FakeControlBackend backend;
	backend.admit_steps = false;
	MiddlewareCore core(backend);

	const auto result = HandleStep(core, 5, [] { return false; }, [](unsigned) {});

	EXPECT_FALSE(result.success);
	EXPECT_EQ(result.status, StepResult::Status::kRejected);
	EXPECT_FALSE(result.message.empty());
}

TEST(RosApiService, StepSucceedsWhenHostCompletesThem)
{
	FakeControlBackend backend;
	backend.admit_steps = true;
	backend.manual_step = { ManualStepTerminalStatus::kCompleted, 0 };
	MiddlewareCore core(backend);
	std::vector<unsigned> feedback;

	const auto result = HandleStep(core, 5, [] { return false; }, [&](unsigned left) { feedback.push_back(left); });

	EXPECT_TRUE(result.success) << result.message;
	EXPECT_EQ(result.status, StepResult::Status::kSucceeded);
	EXPECT_EQ(result.steps_left, 0u);
	ASSERT_FALSE(feedback.empty());
	EXPECT_EQ(feedback.back(), 0u);
	EXPECT_EQ(backend.acknowledge_step_calls, 1) << "the finished request must be collected";
}

TEST(RosApiService, StepCancelsPendingStepsOnClientCancel)
{
	FakeControlBackend backend;
	backend.admit_steps = true;
	backend.manual_step = { ManualStepTerminalStatus::kPending, 4 };
	MiddlewareCore core(backend);
	std::vector<unsigned> feedback;

	const auto result = HandleStep(core, 5, [] { return true; }, [&](unsigned left) { feedback.push_back(left); });

	EXPECT_FALSE(result.success);
	EXPECT_EQ(result.status, StepResult::Status::kCancelled);
	EXPECT_EQ(backend.cancel_step_calls, 1);
	ASSERT_FALSE(feedback.empty());
	EXPECT_EQ(feedback.front(), 4u) << "the steps still pending are reported before the cancel lands";
	EXPECT_EQ(backend.acknowledge_step_calls, 1);
}

// --- gate ---

// Blocks inside the host until released, as a reload waiting for Studio's physics thread does.
class BlockingBackend : public FakeControlBackend
{
public:
	void ControlRequestReset() override
	{
		entered.set_value();
		release.get_future().wait();
	}
	std::promise<void> entered;
	std::promise<void> release;
};

TEST(ControlApiGate, CallsAfterCloseFailWithoutReachingHost)
{
	FakeControlBackend backend;
	MiddlewareCore core(backend);
	ControlApiGate gate(core);
	ASSERT_TRUE(gate.Close(std::chrono::milliseconds(0)));

	const auto result = gate.Run([](MiddlewareCore &c) { return HandleReset(c); });

	EXPECT_FALSE(result.success);
	EXPECT_EQ(result.message, kControlApiClosedMessage);
	EXPECT_EQ(backend.reset_requests, 0);
}

TEST(Quaternion, FactoriesNameTheirOrderAndDefaultIsIdentity)
{
	const auto from_xyzw = Quaternion::FromXYZW(0.1, 0.2, 0.3, 0.9);
	const auto from_wxyz = Quaternion::FromWXYZ(0.9, 0.1, 0.2, 0.3);
	EXPECT_EQ(from_xyzw.x(), from_wxyz.x());
	EXPECT_EQ(from_xyzw.y(), from_wxyz.y());
	EXPECT_EQ(from_xyzw.z(), from_wxyz.z());
	EXPECT_EQ(from_xyzw.w(), from_wxyz.w());
	EXPECT_EQ(from_xyzw.w(), 0.9);

	const Quaternion identity;
	EXPECT_EQ(identity.w(), 1.0);
	EXPECT_EQ(identity.x(), 0.0);
	EXPECT_TRUE(identity.AllFinite());
	EXPECT_FALSE(Quaternion::FromXYZW(0, 0, std::nan(""), 1).AllFinite());
}

TEST(ControlApiGate, CloseMayBeCalledAgain)
{
	FakeControlBackend backend;
	MiddlewareCore core(backend);
	ControlApiGate gate(core);

	EXPECT_TRUE(gate.Close(std::chrono::milliseconds(0)));
	EXPECT_TRUE(gate.Close(std::chrono::milliseconds(0)));
}

TEST(ControlApiGate, OpenGateDispatchesToHost)
{
	FakeControlBackend backend;
	MiddlewareCore core(backend);
	ControlApiGate gate(core);

	const auto result = gate.Run([](MiddlewareCore &c) { return HandleReset(c); });

	EXPECT_TRUE(result.success) << result.message;
	EXPECT_EQ(backend.reset_requests, 1);
}

TEST(ControlApiGate, CloseWaitsForCallInFlight)
{
	BlockingBackend backend;
	MiddlewareCore core(backend);
	ControlApiGate gate(core);
	auto entered = backend.entered.get_future();
	auto call =
	    std::async(std::launch::async, [&] { return gate.Run([](MiddlewareCore &c) { return HandleReset(c); }); });
	ASSERT_EQ(entered.wait_for(std::chrono::seconds(10)), std::future_status::ready);

	// The call still uses the Core, so Close must report that it did not drain.
	EXPECT_FALSE(gate.Close(std::chrono::milliseconds(50)));

	backend.release.set_value();
	EXPECT_TRUE(call.get().success);
	EXPECT_TRUE(gate.Close(std::chrono::seconds(10)));
}

} // namespace
} // namespace mujoco_nexus::studio
