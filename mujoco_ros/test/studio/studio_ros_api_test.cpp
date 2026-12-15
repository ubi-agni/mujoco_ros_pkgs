// The simulation ROS service bodies against a real Studio App with the mujoco_ros adapter attached: each request
// must reach the live model through the Core, and a refused one must leave it alone.

#include <gtest/gtest.h>

#include <mujoco/mujoco.h>
#include <mujoco_nexus/middleware/middleware_core.hpp>
#include <mujoco_nexus/plugin_adapter.hpp>
#include <mujoco_nexus/rendering/render_backend_interface.hpp>
#include <mujoco_nexus/studio/control_api_service.hpp>
#include <mujoco_nexus/studio/studio_adapter.hpp>
#include <mujoco_nexus/studio/studio_control_backend.hpp>
#include <studio/app.h>
#include <studio/hal/graphics_mode.h>
#include <studio/io/resources.h>
#include <studio/launcher.h>
#include <studio/sim/step_control.h>
#include <studio/ux/viewer_role.h>

#include <unistd.h>

#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <future>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace mujoco::studio {

struct AppTestPeer
{
	static void Pause(App &app) { app.step_control_.SetPauseState(StepControl::PauseState::kNormalPaused); }
	static mjModel *Model(App &app) { return app.model(); }
	static mjData *Data(App &app) { return app.data(); }
	static bool Paused(App &app) { return app.step_control_.GetPauseState() != StepControl::PauseState::kUnpaused; }
	static std::uint64_t ModelChange(App &app) { return app.model_change_; }
};

} // namespace mujoco::studio

namespace {

namespace fs = std::filesystem;
using mujoco::studio::App;
using mujoco::studio::AppTestPeer;
using mujoco::studio::ViewerRoleStatus;
using namespace mujoco_nexus::studio;

// "box" is the free body, "arm" hangs on a hinge, "post" is welded to the world (no joint).
constexpr char kModelXml[] = R"(<mujoco><option timestep="0.002"/><worldbody>
<body name="box" pos="0 0 1"><freejoint name="box_free"/>
  <geom name="box_geom" type="box" size="0.1 0.1 0.1" mass="2" friction="0.8 0.01 0.002"/></body>
<body name="arm" pos="1 0 0"><joint name="hinge" type="hinge" axis="0 1 0"/>
  <geom name="link" type="capsule" size="0.05 0.2" mass="1"/></body>
<body name="post" pos="-1 0 0"><geom name="post_geom" type="sphere" size="0.05"/></body>
</worldbody></mujoco>)";

constexpr char kOtherXml[] = R"(<mujoco><worldbody>
<body name="other_body" pos="0 0 1"><freejoint/><geom type="sphere" size="0.1"/></body>
</worldbody></mujoco>)";

struct NoConfig final : mujoco_nexus::middleware::IConfigSource
{
	std::optional<bool> GetBool(const std::string &) const override { return std::nullopt; }
	std::optional<int> GetInt(const std::string &) const override { return std::nullopt; }
	std::optional<double> GetDouble(const std::string &) const override { return std::nullopt; }
	std::optional<std::string> GetString(const std::string &) const override { return std::nullopt; }
	std::optional<std::vector<std::string>> GetStringList(const std::string &) const override { return std::nullopt; }
};

struct NullClock final : mujoco_nexus::middleware::ITimePublisher
{
	void PublishSimTime(mjtNum) override {}
};

struct NoPlugins : mujoco_nexus::IPluginAdapterFactory
{
	std::vector<std::unique_ptr<mujoco_nexus::IPluginAdapter>> CreateAdapters() override { return {}; }
};

constexpr char kAdminHash[] = "secret";

template <bool kEvalMode>
class StudioRosApiBase : public ::testing::Test
{
protected:
	void SetUp() override
	{
		ASSERT_EQ(setenv("HOME", TEST_STUDIO_HOME, 1), 0);
		static int counter = 0;
		dir_ =
		    fs::temp_directory_path() / ("studio_ros_api_" + std::to_string(getpid()) + "_" + std::to_string(counter++));
		fs::create_directories(dir_);
		std::ofstream(dir_ / "model.xml") << kModelXml;
		std::ofstream(dir_ / "other.xml") << kOtherXml;

		backend_.ControlSetAdminHash(kAdminHash);
		core_.AttachPorts(no_config_, clock_);
		core_.AttachPluginFactory(factory_);
		adapter_ = std::make_unique<mujoco_nexus::studio::StudioAdapter>(core_, backend_, offscreen_, false);

		mujoco::studio::RegisterProviders();
		App::Config config;
		config.width       = 640;
		config.height      = 480;
		config.ini_path    = (dir_ / "studio.ini").string();
		config.gfx_mode    = mujoco::studio::GraphicsMode::FilamentVulkanSoftware;
		config.hide_window = true;
		config.may_mutate  = [] { return true; };
		config.viewer_role = [] { return ViewerRoleStatus{ .active = true, .slot_vacant = false }; };
		app_               = std::make_unique<App>(std::move(config));
		backend_.AttachSimControl(app_->sim_control());
		app_->LoadModelFromFile((dir_ / "model.xml").string());
		ASSERT_FALSE(app_->load_failed()) << app_->load_error();
		AppTestPeer::Pause(*app_);
		Frames(3);
	}

	void TearDown() override
	{
		// Close() drops SimControl; keep adapter alive until App joins its physics thread.
		adapter_->Shutdown();
		app_.reset();
		adapter_.reset();
		offscreen_.Shutdown();
		fs::remove_all(dir_);
	}

	void Frames(int n)
	{
		for (int i = 0; i < n; ++i) {
			app_->Update();
			app_->BuildGui();
			app_->Render();
		}
	}

	// Core calls wait for Studio, and Studio only runs here, so the request goes off-thread while frames run.
	template <typename Request>
	auto Run(Request request)
	{
		auto pending = std::async(std::launch::async, std::move(request));
		for (int i = 0; i < 4000 && pending.wait_for(std::chrono::milliseconds(1)) != std::future_status::ready; ++i) {
			Frames(1);
		}
		return pending.get();
	}

	mjModel *model() { return AppTestPeer::Model(*app_); }
	mjData *data() { return AppTestPeer::Data(*app_); }
	int Id(mjtObj type, const char *name) { return mj_name2id(model(), type, name); }
	int QposAdr(const char *joint) { return model()->jnt_qposadr[Id(mjOBJ_JOINT, joint)]; }

	BodyStateRequest Move(double x, double y, double z)
	{
		BodyStateRequest request;
		request.name                  = "box";
		request.pose.position         = { x, y, z };
		request.pose.orientation_xyzw = { 0.0, 0.0, 0.0, 1.0 };
		request.set_pose              = true;
		return request;
	}

	fs::path dir_;
	NoConfig no_config_;
	NullClock clock_;
	NoPlugins factory_;
	mujoco_nexus::studio::StudioControlBackend backend_{ kEvalMode };
	mujoco_nexus::middleware::MiddlewareCore core_{ backend_ };
	mujoco_nexus::rendering::OffscreenHost offscreen_{ mujoco_nexus::rendering::CreateDisabledRenderBackend() };
	std::unique_ptr<mujoco_nexus::studio::StudioAdapter> adapter_;
	std::unique_ptr<App> app_;
};

using StudioRosApi     = StudioRosApiBase<false>;
using StudioRosApiEval = StudioRosApiBase<true>;

TEST_F(StudioRosApi, SetBodyStateMovesTheLiveBodyAndConvertsTheOrientation)
{
	auto request = Move(1.0, 2.0, 3.0);
	// 90 degrees about z, ROS order x y z w.
	const double s                = std::sqrt(0.5);
	request.pose.orientation_xyzw = { 0.0, 0.0, s, s };
	const auto out                = Run([&] { return HandleSetBodyState(core_, request, ""); });
	ASSERT_TRUE(out.success) << out.message;

	const int adr = QposAdr("box_free");
	EXPECT_EQ(data()->qpos[adr], 1.0);
	EXPECT_EQ(data()->qpos[adr + 1], 2.0);
	EXPECT_EQ(data()->qpos[adr + 2], 3.0);
	// MuJoCo order w x y z.
	EXPECT_DOUBLE_EQ(data()->qpos[adr + 3], s);
	EXPECT_DOUBLE_EQ(data()->qpos[adr + 6], s);

	const auto state = Run([&] { return HandleGetBodyState(core_, "box", ""); });
	ASSERT_TRUE(state.success) << state.message;
	EXPECT_EQ(state.pose.position[2], 3.0);
	EXPECT_DOUBLE_EQ(state.pose.orientation_xyzw[2], s);
	EXPECT_DOUBLE_EQ(state.pose.orientation_xyzw[3], s);
}

TEST_F(StudioRosApi, SetBodyStateOnAJointedBodyIsRefusedAndNothingMoves)
{
	const std::vector<double> before(data()->qpos, data()->qpos + model()->nq);
	BodyStateRequest request = Move(5.0, 5.0, 5.0);
	request.name             = "arm";
	const auto out           = Run([&] { return HandleSetBodyState(core_, request, ""); });
	EXPECT_FALSE(out.success);
	EXPECT_FALSE(out.message.empty());
	for (int i = 0; i < model()->nq; ++i) {
		EXPECT_EQ(data()->qpos[i], before[static_cast<std::size_t>(i)]) << "qpos " << i;
	}
}

TEST_F(StudioRosApi, GeomPropertiesRoundTrip)
{
	GeomPropertiesRequest request;
	request.name         = "box_geom";
	request.friction     = { 0.5, 0.02, 0.003 };
	request.set_friction = true;
	ASSERT_TRUE(Run([&] { return HandleSetGeomProperties(core_, request, ""); }).success);

	const int g = Id(mjOBJ_GEOM, "box_geom");
	EXPECT_EQ(model()->geom_friction[3 * g], 0.5);
	const auto got = Run([&] { return HandleGetGeomProperties(core_, "box_geom", ""); });
	ASSERT_TRUE(got.success) << got.message;
	EXPECT_EQ(got.friction[0], 0.5);
	EXPECT_EQ(got.friction[2], 0.003);
}

TEST_F(StudioRosApi, GravityRoundTripReachesTheLiveModel)
{
	const auto set = Run([&] { return HandleSetGravity(core_, { 0.0, 0.0, -1.5 }, ""); });
	ASSERT_TRUE(set.success) << set.message;
	EXPECT_EQ(model()->opt.gravity[2], -1.5);
	const auto got = Run([&] { return HandleGetGravity(core_, ""); });
	ASSERT_TRUE(got.success) << got.message;
	EXPECT_EQ(got.gravity[2], -1.5);
}

TEST_F(StudioRosApi, SimInfoDescribesTheLoadedModel)
{
	const auto info = Run([&] { return HandleGetSimInfo(core_); });
	ASSERT_TRUE(info.success) << info.message;
	EXPECT_TRUE(info.info.model_valid);
	EXPECT_TRUE(info.info.paused);
	EXPECT_GE(info.info.load_count, 1);
	EXPECT_EQ(fs::path(info.info.model_path).filename(), "model.xml");
	EXPECT_EQ(info.info.loading_state, 0);

	const auto loading = Run([&] { return HandleGetLoadingState(core_); });
	EXPECT_EQ(loading.value, 0);
	EXPECT_EQ(loading.description, "Simulation is ready");
}

TEST_F(StudioRosApi, SetRtFactorViaControlApiShowsInSimInfo)
{
	ASSERT_TRUE(Run([&] { return HandleSetRealTimeFactor(core_, 2.0, ""); }).success);
	const auto info = Run([&] { return HandleGetSimInfo(core_); });
	EXPECT_FLOAT_EQ(info.info.rt_setting, 2.0f);

	const auto negative = Run([&] { return HandleSetRealTimeFactor(core_, -1.0, ""); });
	EXPECT_FALSE(negative.success) << "a negative factor is refused, not clamped";
	EXPECT_FLOAT_EQ(Run([&] { return HandleGetSimInfo(core_); }).info.rt_setting, 2.0f);
}

TEST_F(StudioRosApi, SetPauseUnpausesAndPausesTheHost)
{
	ASSERT_TRUE(AppTestPeer::Paused(*app_));
	ASSERT_TRUE(Run([&] { return HandleSetPause(core_, false, ""); }).success);
	Frames(5);
	EXPECT_FALSE(AppTestPeer::Paused(*app_));
	ASSERT_TRUE(Run([&] { return HandleSetPause(core_, true, ""); }).success);
	Frames(5);
	EXPECT_TRUE(AppTestPeer::Paused(*app_));
}

TEST_F(StudioRosApi, StepAdvancesAPausedSimulationByTheRequestedSteps)
{
	const double dt     = model()->opt.timestep;
	const double before = data()->time;
	std::vector<unsigned> feedback;
	const auto out = Run(
	    [&] { return HandleStep(core_, 5, [] { return false; }, [&](unsigned left) { feedback.push_back(left); }); });
	ASSERT_EQ(out.status, StepResult::Status::kSucceeded) << out.message;
	EXPECT_NEAR(data()->time - before, 5 * dt, 1e-9);
}

TEST_F(StudioRosApi, ResetPutsTheBodyBackAtItsInitialPose)
{
	ASSERT_TRUE(Run([&] { return HandleSetBodyState(core_, Move(4.0, 0.0, 4.0), ""); }).success);
	ASSERT_EQ(data()->qpos[QposAdr("box_free")], 4.0);
	const auto out = Run([&] { return HandleReset(core_); });
	ASSERT_TRUE(out.success) << out.message;
	Frames(5);
	EXPECT_EQ(data()->qpos[QposAdr("box_free")], model()->qpos0[QposAdr("box_free")]);
}

TEST_F(StudioRosApi, ReloadEmptyReloadsTheCurrentModel)
{
	// Buffer-backed stock reload may reuse the same mjModel*; model_change_ is the durable rebuild signal.
	const std::uint64_t before = AppTestPeer::ModelChange(*app_);
	ASSERT_TRUE(Run([&] { return HandleReload(core_, "", ""); }).success);
	for (int i = 0; i < 400 && AppTestPeer::ModelChange(*app_) == before; ++i) {
		Frames(1);
	}
	EXPECT_GT(AppTestPeer::ModelChange(*app_), before) << "the host rebuilt the model";
	EXPECT_EQ(model()->nbody, 4);
}

TEST_F(StudioRosApi, ReloadWithAPathLoadsThatModel)
{
	const auto out = Run([&] { return HandleReload(core_, (dir_ / "other.xml").string(), ""); });
	ASSERT_TRUE(out.success) << out.message;
	EXPECT_EQ(mj_name2id(model(), mjOBJ_BODY, "other_body"), 1);
	EXPECT_EQ(model()->nbody, 2);
}

TEST_F(StudioRosApi, ReloadWithMjcfTextLoadsThatModel)
{
	const auto out = Run([&] { return HandleReload(core_, kOtherXml, ""); });
	ASSERT_TRUE(out.success) << out.message;
	EXPECT_GE(mj_name2id(model(), mjOBJ_BODY, "other_body"), 0);
}

TEST_F(StudioRosApi, ReloadOfABrokenModelKeepsTheLoadedOne)
{
	const mjModel *before = model();
	const auto out        = Run([&] { return HandleReload(core_, "<mujoco><nope/></mujoco>", ""); });
	EXPECT_FALSE(out.success);
	EXPECT_FALSE(out.message.empty());
	EXPECT_EQ(model(), before);
}

TEST_F(StudioRosApiEval, RefusesEveryRequestWithABadAdminHashAndChangesNothing)
{
	const mjModel *model_before = model();
	const double gravity        = model()->opt.gravity[2];
	// Only pausing is guarded by the hash: it stops a running simulation, while unpausing is how clients start one.
	ASSERT_TRUE(Run([&] { return HandleSetPause(core_, false, ""); }).success);
	Frames(5);
	ASSERT_FALSE(AppTestPeer::Paused(*app_));
	EXPECT_FALSE(Run([&] { return HandleSetPause(core_, true, "wrong"); }).success);
	Frames(5);
	EXPECT_FALSE(AppTestPeer::Paused(*app_)) << "a refused pause leaves the simulation running";
	EXPECT_FALSE(Run([&] { return HandleSetBodyState(core_, Move(9.0, 9.0, 9.0), "wrong"); }).success);
	EXPECT_FALSE(Run([&] { return HandleSetGravity(core_, { 0.0, 0.0, 0.0 }, "wrong"); }).success);
	EXPECT_FALSE(Run([&] { return HandleSetRealTimeFactor(core_, 5.0, "wrong"); }).success);
	EXPECT_FALSE(Run([&] { return HandleReload(core_, "", "wrong"); }).success);
	EXPECT_FALSE(Run([&] { return HandleReset(core_); }).success) << "reset carries no hash";
	// The simulation runs here, so the body falls; it must not have jumped to the refused pose.
	EXPECT_LT(data()->qpos[QposAdr("box_free") + 2], 1.5);
	EXPECT_EQ(model(), model_before) << "a refused reload keeps the model";
	EXPECT_EQ(model()->opt.gravity[2], gravity);
	EXPECT_FLOAT_EQ(Run([&] { return HandleGetSimInfo(core_); }).info.rt_setting, 1.0f);
}

TEST_F(StudioRosApiEval, AcceptsTheRightAdminHash)
{
	EXPECT_TRUE(Run([&] { return HandleSetBodyState(core_, Move(1.0, 1.0, 1.0), kAdminHash); }).success);
	EXPECT_TRUE(Run([&] { return HandleSetRealTimeFactor(core_, 2.0, kAdminHash); }).success);
	ASSERT_TRUE(Run([&] { return HandleSetPause(core_, false, ""); }).success);
	Frames(5);
	ASSERT_FALSE(AppTestPeer::Paused(*app_));
	EXPECT_TRUE(Run([&] { return HandleSetPause(core_, true, kAdminHash); }).success);
	Frames(5);
	EXPECT_TRUE(AppTestPeer::Paused(*app_));
}

} // namespace
