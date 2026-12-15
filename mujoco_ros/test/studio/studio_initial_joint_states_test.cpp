// Initial joint states through MiddlewareCore on a real Studio App with the mujoco_ros adapter attached.
// Positions and velocities land in the live data; a request that names an unknown joint or a wrong value count
// changes nothing.

#include <gtest/gtest.h>

#include <mujoco/mujoco.h>
#include <mujoco_nexus/middleware/middleware_core.hpp>
#include <mujoco_nexus/plugin_adapter.hpp>
#include <mujoco_nexus/rendering/render_backend_interface.hpp>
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
};

} // namespace mujoco::studio

namespace {

namespace fs = std::filesystem;
using mujoco::studio::App;
using mujoco::studio::AppTestPeer;
using mujoco::studio::ViewerRoleStatus;
using mujoco_nexus::EqConstraintEdit;

// "slide" and "hinge" take one value, "ball" four (quaternion) or three (velocity), "box_free" seven or six.
constexpr char kModelXml[] = R"(<mujoco><option timestep="0.002"/><worldbody>
<body name="box" pos="0 0 1"><freejoint name="box_free"/>
  <geom type="box" size="0.1 0.1 0.1" mass="2"/></body>
<body name="arm" pos="1 0 0"><joint name="hinge" type="hinge" axis="0 1 0"/>
  <geom type="capsule" size="0.05 0.2" mass="1"/></body>
<body name="rod" pos="2 0 0"><joint name="slide" type="slide" axis="1 0 0"/>
  <geom type="capsule" size="0.05 0.2" mass="1"/></body>
<body name="ball" pos="3 0 0"><joint name="ball" type="ball"/>
  <geom type="capsule" size="0.05 0.2" mass="1"/></body>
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

class StudioInitialJointStates : public ::testing::Test
{
protected:
	void SetUp() override
	{
		ASSERT_EQ(setenv("HOME", TEST_STUDIO_HOME, 1), 0);
		static int counter = 0;
		dir_               = fs::temp_directory_path() /
		       ("studio_initial_joint_states_" + std::to_string(getpid()) + "_" + std::to_string(counter++));
		fs::create_directories(dir_);
		std::ofstream(dir_ / "model.xml") << kModelXml;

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

	template <typename Request>
	auto Run(Request request)
	{
		auto pending = std::async(std::launch::async, std::move(request));
		for (int i = 0; i < 2000 && pending.wait_for(std::chrono::milliseconds(1)) != std::future_status::ready; ++i) {
			Frames(1);
		}
		return pending.get();
	}

	void Load(const mujoco_nexus::InitialJointStates &states)
	{
		Run([&] { core_.LoadInitialJointStates(states); });
	}

	mjModel *model() { return AppTestPeer::Model(*app_); }
	mjData *data() { return AppTestPeer::Data(*app_); }
	int Id(const char *name) { return mj_name2id(model(), mjOBJ_JOINT, name); }
	int QposAdr(const char *joint) { return model()->jnt_qposadr[Id(joint)]; }
	int DofAdr(const char *joint) { return model()->jnt_dofadr[Id(joint)]; }

	fs::path dir_;
	NoConfig no_config_;
	NullClock clock_;
	NoPlugins factory_;
	mujoco_nexus::studio::StudioControlBackend backend_{ /*eval_mode=*/false };
	mujoco_nexus::middleware::MiddlewareCore core_{ backend_ };
	mujoco_nexus::rendering::OffscreenHost offscreen_{ mujoco_nexus::rendering::CreateDisabledRenderBackend() };
	std::unique_ptr<mujoco_nexus::studio::StudioAdapter> adapter_;
	std::unique_ptr<App> app_;
};

TEST_F(StudioInitialJointStates, LoadInitialJointStatesAppliesParamMaps)
{
	data()->qvel[DofAdr("hinge")]         = 9.0; // a position write clears the joint's old velocity
	data()->qfrc_applied[DofAdr("hinge")] = 4.0;
	data()->qfrc_applied[DofAdr("slide")] = 5.0;

	mujoco_nexus::InitialJointStates states;
	states.positions["hinge"]     = { 0.25 };
	states.positions["slide"]     = { -0.4 };
	states.positions["ball"]      = { 0.0, 1.0, 0.0, 0.0 };
	states.positions["box_free"]  = { 0.1, 0.2, 3.0, 1.0, 0.0, 0.0, 0.0 };
	states.velocities["slide"]    = { 0.7 };
	states.velocities["ball"]     = { 0.1, 0.2, 0.3 };
	states.velocities["box_free"] = { 1, 2, 3, 4, 5, 6 };
	Load(states);

	const mjData *d = data();
	EXPECT_EQ(d->qpos[QposAdr("hinge")], 0.25);
	EXPECT_EQ(d->qvel[DofAdr("hinge")], 0.0);
	EXPECT_EQ(d->qfrc_applied[DofAdr("hinge")], 0.0);
	EXPECT_EQ(d->qpos[QposAdr("slide")], -0.4);
	EXPECT_EQ(d->qvel[DofAdr("slide")], 0.7);
	EXPECT_EQ(d->qfrc_applied[DofAdr("slide")], 0.0);
	for (int i = 0; i < 4; ++i) {
		EXPECT_EQ(d->qpos[QposAdr("ball") + i], states.positions["ball"][static_cast<std::size_t>(i)]);
	}
	for (int i = 0; i < 3; ++i) {
		EXPECT_EQ(d->qvel[DofAdr("ball") + i], states.velocities["ball"][static_cast<std::size_t>(i)]);
	}
	for (int i = 0; i < 7; ++i) {
		EXPECT_EQ(d->qpos[QposAdr("box_free") + i], states.positions["box_free"][static_cast<std::size_t>(i)]);
	}
	for (int i = 0; i < 6; ++i) {
		EXPECT_EQ(d->qvel[DofAdr("box_free") + i], states.velocities["box_free"][static_cast<std::size_t>(i)]);
	}
	EXPECT_EQ(d->xpos[3 * mj_name2id(model(), mjOBJ_BODY, "box") + 2], 3.0) << "derived poses follow the write";
}

TEST_F(StudioInitialJointStates, InvalidRequestChangesNothing)
{
	const std::vector<double> qpos(data()->qpos, data()->qpos + model()->nq);
	const std::vector<double> qvel(data()->qvel, data()->qvel + model()->nv);

	mujoco_nexus::InitialJointStates unknown;
	unknown.positions["hinge"]   = { 0.5 };
	unknown.positions["nothing"] = { 0.5 };
	EXPECT_THROW(Load(unknown), std::invalid_argument);

	mujoco_nexus::InitialJointStates wrong_count;
	wrong_count.positions["hinge"] = { 0.5 };
	wrong_count.velocities["ball"] = { 0.1, 0.2 };
	EXPECT_THROW(Load(wrong_count), std::invalid_argument);

	mujoco_nexus::InitialJointStates not_finite;
	not_finite.positions["hinge"] = { std::nan("") };
	EXPECT_THROW(Load(not_finite), std::invalid_argument);

	mujoco_nexus::InitialJointStates unknown_velocity;
	unknown_velocity.velocities["nothing"] = { 1.0 };
	EXPECT_THROW(Load(unknown_velocity), std::invalid_argument);

	EXPECT_EQ(std::vector<double>(data()->qpos, data()->qpos + model()->nq), qpos);
	EXPECT_EQ(std::vector<double>(data()->qvel, data()->qvel + model()->nv), qvel);
}

TEST_F(StudioInitialJointStates, EmptyRequestIsANoOp)
{
	EXPECT_NO_THROW(Load({}));
}

} // namespace
