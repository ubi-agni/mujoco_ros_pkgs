// Reload world through a real Studio App with the mujoco_ros adapter attached: the session's world file is
// re-parsed, its cached robot composed into it, and the result replaces the live model with the running dynamics
// kept (ADR 2026-12-04-bf61). A world that cannot be parsed or whose state cannot be carried over keeps the prior
// model and reports the error.

#include <gtest/gtest.h>

#include <mujoco/mujoco.h>
#include <mujoco_ros/middleware/middleware_core.hpp>
#include <mujoco_ros/plugin_adapter.hpp>
#include <mujoco_ros/rendering/render_backend_interface.hpp>
#include <mujoco_ros/studio/initial_load.hpp>
#include <mujoco_ros/studio/studio_adapter.hpp>
#include <mujoco_ros/studio/studio_control_backend.hpp>
#include <studio/app.h>
#include <studio/hal/graphics_mode.h>
#include <studio/io/resources.h>
#include <studio/launcher.h>
#include <studio/sim/step_control.h>
#include <studio/ux/viewer_role.h>

#include <unistd.h>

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

class LoadCountingPlugin : public mujoco_ros::IPluginAdapter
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
	mujoco_ros::PluginStat Statistics() const override { return { name_, name_ }; }

private:
	std::string name_ = "studio_reload_world_test.load_counter";
};

struct NoConfig final : mujoco_ros::middleware::IConfigSource
{
	std::optional<bool> GetBool(const std::string &) const override { return std::nullopt; }
	std::optional<int> GetInt(const std::string &) const override { return std::nullopt; }
	std::optional<double> GetDouble(const std::string &) const override { return std::nullopt; }
	std::optional<std::string> GetString(const std::string &) const override { return std::nullopt; }
	std::optional<std::vector<std::string>> GetStringList(const std::string &) const override { return std::nullopt; }
};

struct NullClock final : mujoco_ros::middleware::ITimePublisher
{
	void PublishSimTime(mjtNum) override {}
};

struct Factory : mujoco_ros::IPluginAdapterFactory
{
	std::vector<std::unique_ptr<mujoco_ros::IPluginAdapter>> CreateAdapters() override
	{
		std::vector<std::unique_ptr<mujoco_ros::IPluginAdapter>> adapters;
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

		mujoco_ros::DescriptionBundle bundle;
		bundle.urdf.kind = mujoco_ros::DescriptionSource::Kind::kFile;
		bundle.urdf.path = (dir_ / "robot.urdf").string();
		bundle.base_mode = mujoco_ros::BaseMode::kFixed;
		const auto load  = mujoco_ros::studio::ResolveInitialLoad(world_path_, bundle);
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
		adapter_ = std::make_unique<mujoco_ros::studio::StudioAdapter>(core_, backend_, offscreen_, false);

		mujoco::studio::RegisterProviders();
		App::Config config;
		config.width       = 640;
		config.height      = 480;
		config.ini_path    = (dir_ / "studio.ini").string();
		config.gfx_mode    = mujoco::studio::GraphicsMode::FilamentOpenGlHeadless;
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
		app_.reset();
		if (adapter_) {
			adapter_->Shutdown();
			adapter_.reset();
		}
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
		auto accepted = std::async(std::launch::async, [this] { return core_.RequestReloadWorld(); });
		while (accepted.wait_for(std::chrono::milliseconds(1)) != std::future_status::ready) {
			Frames(1);
		}
		return accepted.get();
	}

	int QposAdr(const char *joint) { return model()->jnt_qposadr[mj_name2id(model(), mjOBJ_JOINT, joint)]; }

	mjModel *model() { return AppTestPeer::Model(*app_); }
	mjData *data() { return AppTestPeer::Data(*app_); }

	fs::path dir_;
	std::string world_path_;
	NoConfig no_config_;
	NullClock clock_;
	Factory factory_;
	mujoco_ros::studio::StudioControlBackend backend_{ /*eval_mode=*/false };
	mujoco_ros::middleware::MiddlewareCore core_{ backend_ };
	mujoco_ros::rendering::OffscreenHost offscreen_{ mujoco_ros::rendering::CreateDisabledRenderBackend() };
	std::unique_ptr<mujoco_ros::studio::StudioAdapter> adapter_;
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
	mujoco_ros::ModelEditBatch batch;
	batch.joint_edits.push_back({ "joint_1", mujoco_ros::ModelEditField::kDofArmature, 0.9 });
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

TEST(StudioReloadWorldSession, WithoutSessionIsRefused)
{
	mujoco_ros::studio::StudioControlBackend backend(/*eval_mode=*/false);
	mujoco_ros::middleware::MiddlewareCore core(backend);
	EXPECT_FALSE(core.RequestReloadWorld()) << "no description bundle, nothing to recompose";
}

} // namespace
