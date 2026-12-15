// Reload world through a real Studio App with the mujoco_ros adapter attached: the session's world file is
// re-parsed, its cached robot composed into it, and the result replaces the live model with the running dynamics
// kept (ADR 2026-12-04-bf61). A world that cannot be parsed or whose state cannot be carried over keeps the prior
// model and reports the error.

#include <gtest/gtest.h>

#include <mujoco/mujoco.h>
#include <mujoco_nexus/middleware/middleware_core.hpp>
#include <mujoco_nexus/plugin_adapter.hpp>
#include <mujoco_nexus/rendering/render_backend_interface.hpp>
#include <mujoco_nexus/studio/initial_load.hpp>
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
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <future>
#include <iterator>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace mujoco::studio {

struct AppTestPeer
{
	static void Pause(App &app) { app.step_control_.SetPauseState(StepControl::PauseState::kNormalPaused); }
	static mjModel *Model(App &app) { return app.model(); }
	static mjData *Data(App &app) { return app.data(); }
	static std::uint64_t ModelChange(App &app) { return app.model_change_; }
};

} // namespace mujoco::studio

namespace {

namespace fs = std::filesystem;
using mujoco::studio::App;
using mujoco::studio::AppTestPeer;
using mujoco::studio::ViewerRoleStatus;

// The world owns one slider joint with an integrator actuator, so the running state has qpos, qvel, ctrl and act on
// top of the robot's joint.
constexpr char kWorldPrefix[] = R"(<mujoco model="reload_world_test">
  <worldbody>
    <frame name="spawn_frame" pos="0 0 0"/>
    <geom name="floor" type="plane" size="2 2 0.1"/>
    <body name="slider" pos="0 1 1">
      <joint name="slider_joint" type="slide" axis="1 0 0"/>
      <geom type="sphere" size="0.05" contype="0" conaffinity="0"/>
    </body>)";

constexpr char kWorldSuffix[] = R"(
  </worldbody>
  <actuator>
    <general name="act_a" joint="slider_joint" dyntype="integrator" gainprm="1"/>
  </actuator>
</mujoco>)";

std::string World(const std::string &extra_bodies = "")
{
	return std::string(kWorldPrefix) + extra_bodies + kWorldSuffix;
}

const std::string kCrate = R"(<geom name="crate" type="box" size="0.1 0.1 0.1" pos="1 0 0.1"/>)";
const std::string kFreeBody =
    R"(<body name="block" pos="1 0 1"><freejoint name="block_free"/><geom type="box" size="0.1 0.1 0.1"/></body>)";

std::atomic<int> plugin_loads{ 0 };

class LoadCountingPlugin : public mujoco_nexus::IPluginAdapter
{
public:
	const std::string &Name() const override { return name_; }
	const std::string &Type() const override { return name_; }
	bool Load(const mjModel *, mjData *, std::string &) override
	{
		++plugin_loads;
		return true;
	}
	void Passive(const mjModel *, mjData *) override {}
	void Control(const mjModel *, mjData *) override {}
	void LastStage(const mjModel *, mjData *) override {}
	void Render(const mjModel *, mjData *, mjvScene *) override {}
	void Reset() override {}
	void GeometryChanged(const mjModel *, mjData *, int) override {}
	mujoco_nexus::PluginStat Statistics() const override { return { name_, name_ }; }

private:
	std::string name_ = "studio_reload_world_test.load_counter";
};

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

struct Factory : mujoco_nexus::IPluginAdapterFactory
{
	std::vector<std::unique_ptr<mujoco_nexus::IPluginAdapter>> CreateAdapters() override
	{
		std::vector<std::unique_ptr<mujoco_nexus::IPluginAdapter>> adapters;
		adapters.push_back(std::make_unique<LoadCountingPlugin>());
		return adapters;
	}
};

std::vector<std::string> JointNames(const mjModel &model)
{
	std::vector<std::string> names;
	for (int i = 0; i < model.njnt; ++i) {
		names.emplace_back(mj_id2name(&model, mjOBJ_JOINT, i));
	}
	return names;
}

class StudioReloadWorld : public ::testing::Test
{
protected:
	void SetUp() override
	{
		ASSERT_EQ(setenv("HOME", TEST_STUDIO_HOME, 1), 0);
		static int counter = 0;
		dir_               = fs::temp_directory_path() /
		       ("studio_reload_world_" + std::to_string(getpid()) + "_" + std::to_string(counter++));
		fs::create_directories(dir_);
		std::ofstream(dir_ / "robot.urdf") << std::ifstream(std::string(TEST_RESOURCES_DIR) + "/two_link_robot.urdf")
		                                          .rdbuf();
		world_path_ = (dir_ / "world.xml").string();
		WriteWorld(World());

		mujoco_nexus::DescriptionBundle bundle;
		bundle.urdf.kind = mujoco_nexus::DescriptionSource::Kind::kFile;
		bundle.urdf.path = (dir_ / "robot.urdf").string();
		bundle.base_mode = mujoco_nexus::BaseMode::kFixed;
		const auto load  = mujoco_nexus::studio::ResolveInitialLoad(world_path_, bundle);
		// Studio loads the composed temp file; nothing reads it after that.
		struct Remove
		{
			std::string path;
			~Remove() { std::remove(path.c_str()); }
		} remove{ load.temp_file };
		ASSERT_TRUE(load.world_reload.has_value()) << "the initial load of a bundle starts a world reload session";
		backend_.SetWorldReloadSession(*load.world_reload);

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
		app_->LoadModelFromFile(load.model_file);
		ASSERT_FALSE(app_->load_failed()) << app_->load_error();
		AppTestPeer::Pause(*app_);
		Frames(3);
	}

	void TearDown() override
	{
		if (adapter_) {
			adapter_->Shutdown();
		}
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

	void WriteWorld(const std::string &xml) { std::ofstream(world_path_, std::ios::trunc) << xml; }

	// Reload world waits for Studio to install the model, and Studio only runs here, so the request goes off-thread.
	bool Reload()
	{
		return Pump([this] { return core_.RequestReloadWorld(); });
	}

	bool ReloadFrom(const std::string &world, const std::optional<mujoco_nexus::WorldPlacement> &pose = std::nullopt)
	{
		return Pump([this, world, pose] { return core_.RequestReloadWorldFromPath(world, pose); });
	}

	template <typename Request>
	bool Pump(Request request)
	{
		auto accepted = std::async(std::launch::async, std::move(request));
		while (accepted.wait_for(std::chrono::milliseconds(1)) != std::future_status::ready) {
			Frames(1);
		}
		return accepted.get();
	}

	std::string WriteWorldFile(const char *name, const std::string &xml)
	{
		const std::string path = (dir_ / name).string();
		std::ofstream(path, std::ios::trunc) << xml;
		return path;
	}

	// The robot's root body position in its parent frame, which the compose placed.
	std::array<double, 3> RobotBase()
	{
		const int body = mj_name2id(model(), mjOBJ_BODY, "base_link");
		EXPECT_GE(body, 0);
		return { model()->body_pos[3 * body], model()->body_pos[3 * body + 1], model()->body_pos[3 * body + 2] };
	}

	int QposAdr(const char *joint) { return model()->jnt_qposadr[mj_name2id(model(), mjOBJ_JOINT, joint)]; }

	mjModel *model() { return AppTestPeer::Model(*app_); }
	mjData *data() { return AppTestPeer::Data(*app_); }

	fs::path dir_;
	std::string world_path_;
	NoConfig no_config_;
	NullClock clock_;
	Factory factory_;
	mujoco_nexus::studio::StudioControlBackend backend_{ /*eval_mode=*/false };
	mujoco_nexus::middleware::MiddlewareCore core_{ backend_ };
	mujoco_nexus::rendering::OffscreenHost offscreen_{ mujoco_nexus::rendering::CreateDisabledRenderBackend() };
	std::unique_ptr<mujoco_nexus::studio::StudioAdapter> adapter_;
	std::unique_ptr<App> app_;
};

TEST_F(StudioReloadWorld, SuccessfulWorldEditAddsGeomAndKeepsRobotJointNames)
{
	ASSERT_LT(mj_name2id(model(), mjOBJ_GEOM, "crate"), 0);
	const auto joints_before   = JointNames(*model());
	const int nq               = model()->nq;
	const std::uint64_t before = AppTestPeer::ModelChange(*app_);
	const int slider           = QposAdr("slider_joint");
	const int robot            = QposAdr("joint_1");
	ASSERT_EQ(model()->nu, 1);
	ASSERT_EQ(model()->na, 1);
	data()->qpos[slider]   = 0.4;
	data()->qpos[robot]    = -0.3;
	data()->qvel[0]        = -0.2;
	data()->ctrl[0]        = 0.5;
	data()->act[0]         = 0.3;
	data()->time           = 2.5;
	const auto generation  = core_.plugin_generation().value();
	const int loads_before = plugin_loads.load();

	WriteWorld(World(kCrate));
	ASSERT_TRUE(Reload());
	Frames(3);

	ASSERT_GT(AppTestPeer::ModelChange(*app_), before) << "the new model was installed: " << app_->load_error();
	EXPECT_GE(mj_name2id(model(), mjOBJ_GEOM, "crate"), 0) << "the edited world's geom is present";
	EXPECT_EQ(JointNames(*model()), joints_before) << "the robot is the session's converted robot";
	EXPECT_EQ(model()->nq, nq);
	EXPECT_EQ(data()->qpos[QposAdr("slider_joint")], 0.4) << "Reload world keeps the running pose";
	EXPECT_EQ(data()->qpos[QposAdr("joint_1")], -0.3);
	EXPECT_EQ(data()->qvel[0], -0.2);
	EXPECT_EQ(data()->ctrl[0], 0.5);
	EXPECT_EQ(data()->act[0], 0.3);
	EXPECT_EQ(data()->time, 2.5) << "no ResetPhysics";
	EXPECT_EQ(core_.plugin_generation().value() - generation, 1u) << "the swap rebinds like a recompile";
	EXPECT_EQ(plugin_loads.load() - loads_before, 1) << "plugins are rebuilt against the new model once";
}

TEST_F(StudioReloadWorld, SwappedWorldIsWhatAStockReloadLoads)
{
	WriteWorld(World(kCrate));
	ASSERT_TRUE(Reload());
	Frames(2);
	ASSERT_GE(mj_name2id(model(), mjOBJ_GEOM, "crate"), 0);
	const std::uint64_t before = AppTestPeer::ModelChange(*app_);

	ASSERT_TRUE(app_->RequestModelReload(app_->native_ui_context()));
	Frames(3);

	ASSERT_GT(AppTestPeer::ModelChange(*app_), before) << "Studio's own reload ran";
	EXPECT_GE(mj_name2id(model(), mjOBJ_GEOM, "crate"), 0) << "it reloaded the swapped world, not the startup compose";
}

TEST_F(StudioReloadWorld, BadWorldKeepsPriorModel)
{
	data()->qpos[0]             = 0.4;
	data()->time                = 2.5;
	mjModel *const model_before = model();
	const std::uint64_t before  = AppTestPeer::ModelChange(*app_);

	WriteWorld("<mujoco><worldbody><geom name=\"broken\"");
	EXPECT_FALSE(Reload()) << "a world that does not parse is refused loudly";
	Frames(3);

	EXPECT_EQ(model(), model_before);
	EXPECT_EQ(AppTestPeer::ModelChange(*app_), before);
	EXPECT_LT(mj_name2id(model(), mjOBJ_GEOM, "broken"), 0);
	EXPECT_EQ(data()->qpos[0], 0.4);
	EXPECT_EQ(data()->time, 2.5);
}

TEST_F(StudioReloadWorld, WorldEditThatCannotCarryStateOverIsRefusedToTheCaller)
{
	data()->qpos[0]             = 0.4;
	mjModel *const model_before = model();
	const std::uint64_t before  = AppTestPeer::ModelChange(*app_);
	const auto generation       = core_.plugin_generation().value();

	// A free body adds DOFs, so the running qpos has no mapping onto the new model.
	WriteWorld(World(kFreeBody));
	EXPECT_FALSE(Reload()) << "the world composes, but the install is refused and the caller must hear it";
	Frames(3);

	EXPECT_EQ(model(), model_before) << "no silent zero-fill swap";
	EXPECT_EQ(AppTestPeer::ModelChange(*app_), before);
	EXPECT_NE(app_->load_error().find("state size"), std::string::npos) << app_->load_error();
	EXPECT_EQ(data()->qpos[0], 0.4);
	EXPECT_EQ(core_.plugin_generation().value(), generation) << "a refused swap does not rebind";
}

TEST_F(StudioReloadWorld, SuccessfulReloadAfterARefusedOneStillInstalls)
{
	WriteWorld(World(kFreeBody));
	ASSERT_FALSE(Reload());

	WriteWorld(World(kCrate));
	ASSERT_TRUE(Reload());
	Frames(2);
	EXPECT_GE(mj_name2id(model(), mjOBJ_GEOM, "crate"), 0);
}

// A live model edit exists only in the running model; the swap would silently lose it.
TEST_F(StudioReloadWorld, PendingLiveModelEditRefusesTheReloadAndKeepsPriorModel)
{
	mujoco_nexus::ModelEditBatch batch;
	batch.joint_edits.push_back({ "joint_1", mujoco_nexus::ModelEditField::kDofArmature, 0.9 });
	const auto id = core_.SubmitModelEditBatch(batch);
	const int dof = model()->jnt_dofadr[mj_name2id(model(), mjOBJ_JOINT, "joint_1")];
	for (int i = 0; i < 20 && model()->dof_armature[dof] != 0.9; ++i) {
		Frames(1);
	}
	ASSERT_EQ(model()->dof_armature[dof], 0.9) << "the model edit was applied";
	ASSERT_TRUE(core_.PollModelEditBatch(id).has_value());
	mjModel *const model_before = model();
	const std::uint64_t before  = AppTestPeer::ModelChange(*app_);

	WriteWorld(World(kCrate));
	EXPECT_FALSE(Reload());
	Frames(3);

	EXPECT_EQ(model(), model_before);
	EXPECT_EQ(AppTestPeer::ModelChange(*app_), before);
	EXPECT_EQ(model()->dof_armature[dof], 0.9) << "the live edit is not lost";
	EXPECT_NE(app_->load_error().find("copy edited model state"), std::string::npos) << app_->load_error();
	EXPECT_LT(mj_name2id(model(), mjOBJ_GEOM, "crate"), 0);
}

TEST_F(StudioReloadWorld, ReloadAfterTheHostShutDownFailsLoudWithoutComposing)
{
	backend_.Close();
	WriteWorld(World(kCrate));
	EXPECT_FALSE(core_.RequestReloadWorld());
}

// An empty world is the stock Reload world: same session, running state kept.
TEST_F(StudioReloadWorld, ReloadWorldEmptyPreservesState)
{
	data()->qpos[QposAdr("slider_joint")] = 0.4;
	data()->qpos[QposAdr("joint_1")]      = -0.3;
	data()->time                          = 2.5;
	const std::uint64_t before            = AppTestPeer::ModelChange(*app_);

	WriteWorld(World(kCrate));
	ASSERT_TRUE(ReloadFrom(""));
	Frames(3);

	ASSERT_GT(AppTestPeer::ModelChange(*app_), before) << app_->load_error();
	EXPECT_GE(mj_name2id(model(), mjOBJ_GEOM, "crate"), 0) << "the session's own world file was reloaded";
	EXPECT_EQ(data()->qpos[QposAdr("slider_joint")], 0.4);
	EXPECT_EQ(data()->qpos[QposAdr("joint_1")], -0.3);
	EXPECT_EQ(data()->time, 2.5);
}

TEST_F(StudioReloadWorld, ReloadWorldEmptyWithPoseIsRefusedInsteadOfIgnoringThePose)
{
	const std::uint64_t before = AppTestPeer::ModelChange(*app_);
	mujoco_nexus::WorldPlacement pose{ { 0, 0, 1 }, { 1, 0, 0, 0 } };
	EXPECT_FALSE(ReloadFrom("", pose));
	Frames(2);
	EXPECT_EQ(AppTestPeer::ModelChange(*app_), before);
}

TEST_F(StudioReloadWorld, ReloadWorldNonEmptyUpdatesSessionThenEmptyUsesNewWorld)
{
	const std::string other               = WriteWorldFile("other_world.xml", World(kCrate));
	data()->qpos[QposAdr("slider_joint")] = 0.4;
	data()->time                          = 2.5;

	ASSERT_TRUE(ReloadFrom(other));
	Frames(3);
	ASSERT_GE(mj_name2id(model(), mjOBJ_GEOM, "crate"), 0) << "the other world's geom is present";
	EXPECT_EQ(data()->qpos[QposAdr("slider_joint")], 0.4) << "the running state is kept like any Reload world";
	EXPECT_EQ(data()->time, 2.5);

	// The old session file would show no crate; only the session's new world has this geom.
	WriteWorldFile("other_world.xml",
	               World(kCrate + R"(<geom name="crate_two" type="box" size="0.1 0.1 0.1" pos="-1 0 0.1"/>)"));
	WriteWorld(World());
	ASSERT_TRUE(Reload());
	Frames(3);
	EXPECT_GE(mj_name2id(model(), mjOBJ_GEOM, "crate_two"), 0) << "an empty reload uses the world the last one chose";
	EXPECT_EQ(data()->qpos[QposAdr("slider_joint")], 0.4);
}

// A full-model path load replaces the composed world and robot; an empty Reload world must not bring them back.
TEST_F(StudioReloadWorld, SuccessfulPathLoadEndsTheSessionSoEmptyReloadWorldKeepsTheLoadedModel)
{
	ASSERT_TRUE(backend_.HasWorldReloadSession());
	ASSERT_GE(mj_name2id(model(), mjOBJ_BODY, "base_link"), 0);
	const std::string loaded = WriteWorldFile("loaded.xml", R"(<mujoco model="loaded">
  <worldbody>
    <geom name="floor" type="plane" size="2 2 0.1"/>
    <body name="cart" pos="0 0 1">
      <joint name="cart_hinge" type="hinge" axis="0 1 0"/>
      <geom type="capsule" size="0.05 0.2"/>
    </body>
  </worldbody>
</mujoco>)");

	char error[1000] = "";
	ASSERT_TRUE(Pump([&] { return core_.LoadModelFromString(loaded, error, sizeof(error)); })) << error;
	Frames(3);
	ASSERT_GE(mj_name2id(model(), mjOBJ_BODY, "cart"), 0);
	ASSERT_LT(mj_name2id(model(), mjOBJ_BODY, "base_link"), 0);
	EXPECT_FALSE(backend_.HasWorldReloadSession()) << "the loaded model is not the session's composition";

	// Edited so a rebuild of the old session would be visible if it ran.
	WriteWorld(World(kCrate));
	Pump([this] { return core_.RequestReloadWorld(); });
	Frames(3);

	EXPECT_GE(mj_name2id(model(), mjOBJ_BODY, "cart"), 0) << "the loaded model is still the running one";
	EXPECT_LT(mj_name2id(model(), mjOBJ_BODY, "base_link"), 0) << "the stale robot was not rebuilt";
	EXPECT_LT(mj_name2id(model(), mjOBJ_GEOM, "crate"), 0) << "the stale world was not rebuilt";
}

TEST_F(StudioReloadWorld, FailedPathLoadKeepsTheSession)
{
	char error[1000] = "";
	EXPECT_FALSE(Pump([&] { return core_.LoadModelFromString((dir_ / "missing.xml").string(), error, sizeof(error)); }));
	Frames(2);
	EXPECT_TRUE(backend_.HasWorldReloadSession()) << "a refused load keeps the prior model and its session";
}

TEST_F(StudioReloadWorld, ReloadWorldNonEmptyKeepsLazySpecSessionConsistent)
{
	const std::string other = WriteWorldFile("other_world.xml", World(kCrate));
	ASSERT_TRUE(ReloadFrom(other));
	Frames(3);

	std::string error;
	mjSpec *spec = backend_.ComposeLiveSpec(error);
	ASSERT_NE(spec, nullptr) << "the session's digest describes the installed world: " << error;
	EXPECT_NE(mjs_findElement(spec, mjOBJ_GEOM, "crate"), nullptr) << "the rebuilt spec is the new world's";
	mj_deleteSpec(spec);
}

TEST_F(StudioReloadWorld, ReloadWorldSetPoseOverridesSpawn)
{
	std::string spawned     = World(kCrate);
	const std::string unset = "pos=\"0 0 0\"";
	spawned.replace(spawned.find(unset), unset.size(), "pos=\"1 2 0\"");
	const std::string other = WriteWorldFile("spawned_world.xml", spawned);

	ASSERT_TRUE(ReloadFrom(other));
	Frames(3);
	EXPECT_NEAR(RobotBase()[0], 1.0, 1e-9) << "without a pose the robot sits at the world's spawn_frame";
	EXPECT_NEAR(RobotBase()[1], 2.0, 1e-9);

	const mujoco_nexus::WorldPlacement pose{ { 0.5, -0.5, 0.3 }, { 1, 0, 0, 0 } };
	ASSERT_TRUE(ReloadFrom(other, pose));
	Frames(3);
	EXPECT_NEAR(RobotBase()[0], 0.5, 1e-9) << "the pose replaces the spawn_frame placement";
	EXPECT_NEAR(RobotBase()[1], -0.5, 1e-9);
	EXPECT_NEAR(RobotBase()[2], 0.3, 1e-9);

	ASSERT_TRUE(Reload());
	Frames(3);
	EXPECT_NEAR(RobotBase()[0], 0.5, 1e-9) << "the pose is frozen into the session for later empty reloads";
	EXPECT_NEAR(RobotBase()[2], 0.3, 1e-9);

	ASSERT_TRUE(ReloadFrom(other));
	Frames(3);
	EXPECT_NEAR(RobotBase()[0], 1.0, 1e-9) << "a reload without a pose goes back to spawn_frame";
}

TEST_F(StudioReloadWorld, ReloadWorldBadNonEmptyWorldKeepsPriorModelAndSession)
{
	const std::uint64_t before  = AppTestPeer::ModelChange(*app_);
	mjModel *const model_before = model();

	EXPECT_FALSE(ReloadFrom((dir_ / "missing_world.xml").string())) << "a world file that does not exist is refused";
	EXPECT_FALSE(ReloadFrom(WriteWorldFile("broken_world.xml", "<mujoco><worldbody><geom name=\"broken\"")));
	EXPECT_FALSE(ReloadFrom("<mujoco/>")) << "MJCF text is not a world path";
	const mujoco_nexus::WorldPlacement not_a_rotation{ { 0, 0, 0 }, { 0, 0, 0, 0 } };
	EXPECT_FALSE(ReloadFrom(WriteWorldFile("ok_world.xml", World(kCrate)), not_a_rotation));
	Frames(3);
	EXPECT_EQ(model(), model_before);
	EXPECT_EQ(AppTestPeer::ModelChange(*app_), before);

	WriteWorld(World(kCrate));
	ASSERT_TRUE(Reload()) << "a refused request left the session on its original world";
	Frames(3);
	EXPECT_GE(mj_name2id(model(), mjOBJ_GEOM, "crate"), 0);
}

TEST(StudioReloadWorldSession, WithoutSessionIsRefused)
{
	mujoco_nexus::studio::StudioControlBackend backend(/*eval_mode=*/false);
	mujoco_nexus::middleware::MiddlewareCore core(backend);
	EXPECT_FALSE(core.RequestReloadWorld()) << "no description bundle, nothing to recompose";
	const std::string world =
	    (fs::temp_directory_path() / ("studio_reload_world_nosession_" + std::to_string(getpid()) + ".xml")).string();
	std::ofstream(world) << World();
	EXPECT_FALSE(core.RequestReloadWorldFromPath(world)) << "no robot to recompose into the world";
	std::remove(world.c_str());
}

} // namespace
