// Attach through a real Studio App with the mujoco_ros adapter attached: an MJCF string is staged on a copy of the
// live spec, compiled, and installed with the running qpos/qvel/ctrl carried over by joint and actuator name
// (ADR 2026-12-03-2e58). Anything that fails keeps the prior model, spec and dynamics.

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

#include <atomic>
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
	static std::uint64_t ModelChange(App &app) { return app.model_change_; }
	static mjSpec *Spec(App &app) { return app.spec(); }
	// The production swap with a hand-built spec: attach can only add objects, so it cannot make a survivor vanish.
	static bool SwapSpec(App &app, mjSpec *spec, std::vector<std::string> removed_bodies = {})
	{
		return app.BuildModel(App::SwapSpecMigratingState{ spec, std::move(removed_bodies) });
	}
};

} // namespace mujoco::studio

namespace {

namespace fs = std::filesystem;
using mujoco::studio::App;
using mujoco::studio::AppTestPeer;
using mujoco::studio::ViewerRoleStatus;

// "arm" owns a named hinge, "wheel" an unnamed one, so both name-key forms are exercised. The second motor is
// unnamed too.
constexpr char kRobotXml[] = R"(<mujoco><option timestep="0.002"/><worldbody>
<body name="arm"><joint name="hinge" type="hinge" axis="0 1 0"/><geom name="link" type="capsule" size="0.05 0.2"/></body>
<body name="wheel" pos="1 0 0"><joint type="hinge" axis="0 0 1"/><geom name="rim" type="sphere" size="0.05"/></body>
</worldbody><actuator><motor name="m" joint="hinge"/><motor joint="hinge" gear="2"/></actuator></mujoco>)";

constexpr char kSphereXml[] = R"(<mujoco><worldbody>
<body name="sphere" pos="0 0 2"><freejoint/><geom name="sphere_geom" type="sphere" size="0.1"/></body>
</worldbody></mujoco>)";

// Hinged under "arm": the new joint lands between the robot's two, shifting the wheel's address.
constexpr char kPendulumXml[] = R"(<mujoco><worldbody>
<body name="pendulum"><joint name="pend" type="hinge" axis="1 0 0"/><geom name="bob" type="sphere" size="0.05"/></body>
</worldbody></mujoco>)";

const fs::path kCubeDir = fs::path(TEST_RESOURCES_DIR) / "attach_cube";

std::atomic<int> plugin_loads{ 0 };
std::atomic<bool> plugin_load_fail{ false };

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

class LoadCountingPlugin : public mujoco_nexus::IPluginAdapter
{
public:
	const std::string &Name() const override { return name_; }
	const std::string &Type() const override { return name_; }
	bool Load(const mjModel *, mjData *, std::string &error) override
	{
		++plugin_loads;
		if (plugin_load_fail.load()) {
			error = "forced load failure";
			return false;
		}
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
	std::string name_ = "studio_attach_detach_test.load_counter";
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

class StudioAttach : public ::testing::Test
{
protected:
	void SetUp() override
	{
		plugin_load_fail.store(false);
		ASSERT_EQ(setenv("HOME", TEST_STUDIO_HOME, 1), 0);
		static int counter = 0;
		dir_ =
		    fs::temp_directory_path() / ("studio_attach_" + std::to_string(getpid()) + "_" + std::to_string(counter++));
		fs::create_directories(dir_);
		std::ofstream(dir_ / "robot.xml") << kRobotXml;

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
		app_->LoadModelFromFile((dir_ / "robot.xml").string());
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

	// Attach waits for Studio to install the model, and Studio only runs here, so the request goes off-thread.
	template <typename Request>
	std::string RunAttach(Request request)
	{
		auto attached = std::async(std::launch::async, std::move(request));
		for (int i = 0; i < 2000 && attached.wait_for(std::chrono::milliseconds(1)) != std::future_status::ready; ++i) {
			Frames(1);
		}
		return attached.get();
	}

	std::string Attach(const std::string &mjcf, const std::string &parent)
	{
		return RunAttach([&] { return core_.AttachFromString(mjcf, parent, ""); });
	}

	std::string AttachPath(const fs::path &path, const std::string &parent)
	{
		return RunAttach([&] { return core_.AttachFromPath(path.string(), parent, ""); });
	}

	std::string AttachSpec(mjSpec *child, const std::string &parent)
	{
		return RunAttach([&] { return core_.AttachFromSpec(child, parent, ""); });
	}

	// Same, for Detach.
	void Detach(const std::string &body)
	{
		auto detached = std::async(std::launch::async, [&] { core_.DetachBody(body, ""); });
		for (int i = 0; i < 2000 && detached.wait_for(std::chrono::milliseconds(1)) != std::future_status::ready; ++i) {
			Frames(1);
		}
		detached.get();
	}

	mjModel *model() { return AppTestPeer::Model(*app_); }
	mjData *data() { return AppTestPeer::Data(*app_); }

	// Replaces the running model by `xml`, paused, with distinctive dynamics.
	void LoadLiveModel(const std::string &xml)
	{
		const fs::path file = dir_ / "live.xml";
		std::ofstream(file, std::ios::trunc) << xml;
		app_->LoadModelFromFile(file.string());
		ASSERT_FALSE(app_->load_failed()) << app_->load_error();
		AppTestPeer::Pause(*app_);
		Frames(3);
		data()->qpos[0] = 0.7;
		data()->time    = 3.25;
		if (model()->nu > 0) {
			data()->ctrl[0] = 0.4;
		}
	}

	// "a" survives, "b" is detached. Site "sa" is the first site and "ja" the first joint, so an actuator or tendon wrap
	// that read the wrong table (site id as body id, joint id as body id) would look at a surviving body or the world.
	// `sections` adds the tendons and actuators; "ma" must be the first actuator, on "ja".
	void LoadTwoBodies(const std::string &sections)
	{
		LoadLiveModel(R"(<mujoco><worldbody>
	<body name="a"><joint name="ja" type="hinge" axis="0 1 0"/><geom type="sphere" size="0.05"/><site name="sa" pos="0 0 0.1"/></body>
	<body name="b" pos="1 0 0"><joint name="jb" type="hinge" axis="0 0 1"/><geom type="sphere" size="0.05"/><site name="sb" pos="0 0 0.1"/></body>
	</worldbody>)" + sections +
		              "</mujoco>");
	}

	// State a refused swap must leave alone.
	struct Snapshot
	{
		mjModel *model;
		std::uint64_t change;
		std::uint64_t generation;
	};
	Snapshot Snap() { return { model(), AppTestPeer::ModelChange(*app_), core_.plugin_generation().value() }; }
	void ExpectKept(const Snapshot &before)
	{
		EXPECT_EQ(model(), before.model) << "the prior model stays";
		EXPECT_EQ(AppTestPeer::ModelChange(*app_), before.change);
		EXPECT_EQ(core_.plugin_generation().value(), before.generation) << "no generation bump, no rebind";
		EXPECT_EQ(data()->qpos[0], 0.7);
		EXPECT_EQ(data()->time, 3.25);
		if (model()->nu > 0) {
			EXPECT_EQ(data()->ctrl[0], 0.4);
		}
	}

	// A copy of the live spec for a test to damage; the swap takes ownership of it.
	mjSpec *StageCopy() { return mj_copySpec(AppTestPeer::Spec(*app_)); }

	// The refused swap's reason, which Studio records as the load error.
	void ExpectSwapRefused(mjSpec *staged, const std::string &reason, std::vector<std::string> removed_bodies = {})
	{
		const Snapshot before = Snap();
		EXPECT_FALSE(AppTestPeer::SwapSpec(*app_, staged, std::move(removed_bodies)));
		EXPECT_NE(app_->load_error().find("cannot be carried over"), std::string::npos) << app_->load_error();
		EXPECT_NE(app_->load_error().find(reason), std::string::npos) << app_->load_error();
		ExpectKept(before);
	}

	int Id(mjtObj type, const char *name) { return mj_name2id(model(), type, name); }
	int QposAdr(const char *joint) { return model()->jnt_qposadr[Id(mjOBJ_JOINT, joint)]; }
	int DofAdr(const char *joint) { return model()->jnt_dofadr[Id(mjOBJ_JOINT, joint)]; }
	// The wheel's hinge has no name; its body does.
	int WheelQposAdr() { return model()->jnt_qposadr[model()->body_jntadr[Id(mjOBJ_BODY, "wheel")]]; }
	int WheelDofAdr() { return model()->jnt_dofadr[model()->body_jntadr[Id(mjOBJ_BODY, "wheel")]]; }

	// Index 0 is "hinge", index 1 the wheel: that is the layout before any attach.
	void SetDistinctDynamics()
	{
		data()->qpos[0] = 0.7;
		data()->qpos[1] = -0.4;
		data()->qvel[0] = -0.3;
		data()->qvel[1] = 0.2;
		data()->ctrl[0] = 0.4;
		data()->ctrl[1] = -0.25;
		data()->time    = 3.25;
	}

	void ExpectSurvivorDynamics()
	{
		EXPECT_EQ(data()->qpos[QposAdr("hinge")], 0.7);
		EXPECT_EQ(data()->qpos[WheelQposAdr()], -0.4);
		EXPECT_EQ(data()->qvel[DofAdr("hinge")], -0.3);
		EXPECT_EQ(data()->qvel[WheelDofAdr()], 0.2);
		EXPECT_EQ(data()->ctrl[Id(mjOBJ_ACTUATOR, "m")], 0.4);
		EXPECT_EQ(data()->ctrl[1], -0.25) << "the unnamed actuator keeps its slot";
		EXPECT_EQ(data()->time, 3.25);
	}

	fs::path dir_;
	NoConfig no_config_;
	NullClock clock_;
	Factory factory_;
	mujoco_nexus::studio::StudioControlBackend backend_{ /*eval_mode=*/false };
	mujoco_nexus::middleware::MiddlewareCore core_{ backend_ };
	mujoco_nexus::rendering::OffscreenHost offscreen_{ mujoco_nexus::rendering::CreateDisabledRenderBackend() };
	std::unique_ptr<mujoco_nexus::studio::StudioAdapter> adapter_;
	std::unique_ptr<App> app_;
};

TEST_F(StudioAttach, AttachSpherePreservesSurvivorQposTime)
{
	SetDistinctDynamics();
	const int nq               = model()->nq;
	const std::uint64_t before = AppTestPeer::ModelChange(*app_);
	const auto generation      = core_.plugin_generation().value();

	EXPECT_EQ(Attach(kSphereXml, "world"), "sphere");

	EXPECT_GT(AppTestPeer::ModelChange(*app_), before) << "the model was replaced";
	EXPECT_EQ(core_.plugin_generation().value() - generation, 1u);
	ASSERT_GE(Id(mjOBJ_BODY, "sphere"), 0);
	EXPECT_EQ(model()->nq, nq + 7) << "the sphere's free joint";
	ExpectSurvivorDynamics();
	// New degrees of freedom start at the MJCF defaults, not at zeros or at the survivors' values.
	const int sphere_dof = model()->jnt_qposadr[model()->body_jntadr[Id(mjOBJ_BODY, "sphere")]];
	EXPECT_EQ(data()->qpos[sphere_dof + 2], 2.0);
	EXPECT_EQ(data()->qpos[sphere_dof + 3], 1.0);
}

TEST_F(StudioAttach, AttachUnderBodyShiftsSurvivorAddressesAndMigratesByName)
{
	SetDistinctDynamics();
	const int wheel_before = WheelQposAdr();

	EXPECT_EQ(Attach(kPendulumXml, "arm"), "pendulum");

	EXPECT_NE(WheelQposAdr(), wheel_before) << "the new joint sits between the two survivors, so index copy would fail";
	ExpectSurvivorDynamics();
	EXPECT_EQ(data()->qpos[QposAdr("pend")], model()->qpos0[QposAdr("pend")]);
}

TEST_F(StudioAttach, AttachBadMjcfKeepsPriorModel)
{
	SetDistinctDynamics();
	mjModel *model_before      = model();
	const std::uint64_t before = AppTestPeer::ModelChange(*app_);
	const auto generation      = core_.plugin_generation().value();

	// Does not parse.
	EXPECT_THROW(Attach("<mujoco><worldbody><body name=", "world"), std::runtime_error);
	// Parses, but a mesh geom without a mesh does not compile.
	constexpr char kUncompilable[] = R"(<mujoco><worldbody>
<body name="broken"><geom name="g" type="mesh"/></body></worldbody></mujoco>)";
	try {
		Attach(kUncompilable, "world");
		FAIL() << "an uncompilable attach must throw";
	} catch (const std::runtime_error &e) {
		EXPECT_NE(std::string(e.what()).size(), 0u) << "the failure is loud";
	}

	EXPECT_EQ(model(), model_before) << "the prior model stays";
	EXPECT_EQ(AppTestPeer::ModelChange(*app_), before);
	EXPECT_EQ(core_.plugin_generation().value(), generation) << "no generation bump, no rebind";
	EXPECT_EQ(data()->qpos[0], 0.7);
	EXPECT_EQ(data()->qvel[0], -0.3);
	EXPECT_EQ(data()->ctrl[0], 0.4);
	EXPECT_EQ(data()->time, 3.25);

	// The failures did not poison the live spec: a good attach still works.
	EXPECT_EQ(Attach(kSphereXml, "world"), "sphere");
	ExpectSurvivorDynamics();
}

TEST_F(StudioAttach, AttachNameCollisionKeepsPrior)
{
	SetDistinctDynamics();
	mjModel *model_before      = model();
	const std::uint64_t before = AppTestPeer::ModelChange(*app_);
	constexpr char kCollides[] = R"(<mujoco><worldbody>
<body name="arm"><freejoint/><geom name="clash" type="sphere" size="0.1"/></body></worldbody></mujoco>)";

	try {
		Attach(kCollides, "world");
		FAIL() << "a name collision must throw";
	} catch (const std::runtime_error &e) {
		EXPECT_NE(std::string(e.what()).find("arm"), std::string::npos) << e.what();
	}

	EXPECT_EQ(model(), model_before);
	EXPECT_EQ(AppTestPeer::ModelChange(*app_), before);
	EXPECT_EQ(data()->qpos[0], 0.7);
	EXPECT_EQ(data()->time, 3.25);
	EXPECT_EQ(Attach(kSphereXml, "world"), "sphere") << "the live spec is intact after the refusal";
}

TEST_F(StudioAttach, AttachMissingParentKeepsPrior)
{
	mjModel *model_before = model();
	EXPECT_THROW(Attach(kSphereXml, "no_such_parent"), std::runtime_error);
	EXPECT_EQ(model(), model_before);
}

// A missing parent must not mean "the world": an object would appear at the origin and the caller would see success.
TEST_F(StudioAttach, AttachEmptyParentKeepsPrior)
{
	SetDistinctDynamics();
	const Snapshot before = Snap();

	try {
		Attach(kSphereXml, "");
		FAIL() << "an empty parent must throw";
	} catch (const std::runtime_error &e) {
		EXPECT_NE(std::string(e.what()).find("parent"), std::string::npos) << e.what();
	}
	EXPECT_THROW(AttachPath(kCubeDir / "cube.xml", ""), std::runtime_error);
	char error[1000] = "";
	mjSpec *child    = mj_parseXMLString(kSphereXml, nullptr, error, sizeof(error));
	ASSERT_NE(child, nullptr) << error;
	EXPECT_THROW(AttachSpec(child, ""), std::runtime_error);
	mj_deleteSpec(child);

	ExpectKept(before);
	EXPECT_LT(Id(mjOBJ_BODY, "sphere"), 0);
	EXPECT_EQ(Attach(kSphereXml, "world"), "sphere") << "the refusals did not poison the live spec";
}

// "worldbody" is the MJCF spelling of the world body.
TEST_F(StudioAttach, AttachUnderWorldbodyAliasSucceeds)
{
	SetDistinctDynamics();

	EXPECT_EQ(Attach(kSphereXml, "worldbody"), "sphere");

	ASSERT_GE(Id(mjOBJ_BODY, "sphere"), 0);
	EXPECT_EQ(model()->body_parentid[Id(mjOBJ_BODY, "sphere")], 0) << "the world body is the parent";
	ExpectSurvivorDynamics();
}

// A frame is a valid parent: the attached body takes the frame's pose.
TEST_F(StudioAttach, AttachUnderFrameSucceeds)
{
	LoadLiveModel(R"(<mujoco><worldbody>
<frame name="mount" pos="1 2 3"><body name="a"><joint name="ja" type="hinge" axis="0 1 0"/>
<geom type="sphere" size="0.05"/></body></frame></worldbody></mujoco>)");
	const std::uint64_t before = AppTestPeer::ModelChange(*app_);

	EXPECT_EQ(Attach(kPendulumXml, "mount"), "pendulum");

	EXPECT_GT(AppTestPeer::ModelChange(*app_), before);
	const int pendulum = Id(mjOBJ_BODY, "pendulum");
	ASSERT_GE(pendulum, 0);
	EXPECT_EQ(model()->body_pos[3 * pendulum + 0], 1.0);
	EXPECT_EQ(model()->body_pos[3 * pendulum + 1], 2.0);
	EXPECT_EQ(model()->body_pos[3 * pendulum + 2], 3.0);
	EXPECT_EQ(data()->qpos[QposAdr("ja")], 0.7);
	EXPECT_EQ(data()->time, 3.25);
}

// The attach returns the child's one top-level body, so a child without exactly one named is refused up front.
TEST_F(StudioAttach, AttachRefusesChildWithoutOneNamedTopLevelBody)
{
	SetDistinctDynamics();
	const Snapshot before            = Snap();
	const std::string bad_children[] = {
		"<mujoco/>",
		"<mujoco><worldbody/></mujoco>",
		R"(<mujoco><worldbody><geom type="plane" size="1 1 0.1"/></worldbody></mujoco>)",
		R"(<mujoco><worldbody><body name="one"><geom type="sphere" size="0.1"/></body>
<body name="two"><geom type="sphere" size="0.1"/></body></worldbody></mujoco>)",
		R"(<mujoco><worldbody><body><geom type="sphere" size="0.1"/></body></worldbody></mujoco>)",
	};

	for (const std::string &child : bad_children) {
		try {
			Attach(child, "world");
			FAIL() << "a child without exactly one named top-level body must throw: " << child;
		} catch (const std::runtime_error &e) {
			EXPECT_NE(std::string(e.what()).find("worldbody"), std::string::npos) << e.what();
		}
	}

	ExpectKept(before);
	EXPECT_EQ(Attach(kSphereXml, "world"), "sphere") << "the refusals did not poison the live spec";
	ExpectSurvivorDynamics();
}

TEST_F(StudioAttach, AttachCubeFromPathPreservesSurvivorQposTime)
{
	SetDistinctDynamics();
	const int nq               = model()->nq;
	const std::uint64_t before = AppTestPeer::ModelChange(*app_);
	const auto generation      = core_.plugin_generation().value();

	EXPECT_EQ(AttachPath(kCubeDir / "cube.xml", "world"), "cube");

	EXPECT_GT(AppTestPeer::ModelChange(*app_), before);
	EXPECT_EQ(core_.plugin_generation().value() - generation, 1u);
	ASSERT_GE(Id(mjOBJ_BODY, "cube"), 0);
	EXPECT_GE(Id(mjOBJ_GEOM, "cube_geom"), 0);
	EXPECT_EQ(model()->nq, nq + 7) << "the cube's free joint";
	ExpectSurvivorDynamics();
}

// The cube's mesh file is found next to the MJCF, whatever the process's working directory is.
TEST_F(StudioAttach, AttachCubeFromPathLoadsMeshNextToFile)
{
	SetDistinctDynamics();
	ASSERT_NE(fs::current_path(), kCubeDir);

	EXPECT_EQ(AttachPath(kCubeDir / "cube_mesh.xml", "world"), "mesh_cube");

	EXPECT_GE(Id(mjOBJ_MESH, "cube_mesh"), 0);
	EXPECT_EQ(model()->geom_type[Id(mjOBJ_GEOM, "mesh_cube_geom")], mjGEOM_MESH);
	ExpectSurvivorDynamics();
}

TEST_F(StudioAttach, AttachFromPathMissingFileKeepsPrior)
{
	SetDistinctDynamics();
	const Snapshot before = Snap();

	try {
		AttachPath(dir_ / "no_such_file.xml", "world");
		FAIL() << "a missing file must throw";
	} catch (const std::runtime_error &e) {
		EXPECT_NE(std::string(e.what()).find("no_such_file.xml"), std::string::npos) << e.what();
	}

	ExpectKept(before);
	EXPECT_EQ(AttachPath(kCubeDir / "cube.xml", "world"), "cube") << "the refusal did not poison the live spec";
	ExpectSurvivorDynamics();
}

TEST_F(StudioAttach, AttachFromPathMissingAssetKeepsPrior)
{
	SetDistinctDynamics();
	const Snapshot before = Snap();
	const fs::path file   = dir_ / "missing_asset.xml";
	std::ofstream(file) << R"(<mujoco><asset><mesh name="m" file="absent.obj"/></asset><worldbody>
<body name="needs_mesh"><geom type="mesh" mesh="m"/></body></worldbody></mujoco>)";

	try {
		AttachPath(file, "world");
		FAIL() << "a missing asset must throw";
	} catch (const std::runtime_error &e) {
		EXPECT_NE(std::string(e.what()).find("absent.obj"), std::string::npos) << e.what();
	}

	ExpectKept(before);
	EXPECT_EQ(AttachPath(kCubeDir / "cube.xml", "world"), "cube");
}

// The caller keeps its spec: Studio attaches a copy, so the same spec attaches again after a detach and can be freed
// while the model is running.
TEST_F(StudioAttach, AttachFromSpecLeavesCallerSpecOwned)
{
	SetDistinctDynamics();
	char error[1000] = "";
	mjSpec *child    = mj_parseXMLString(kSphereXml, nullptr, error, sizeof(error));
	ASSERT_NE(child, nullptr) << error;
	const std::uint64_t before = AppTestPeer::ModelChange(*app_);

	EXPECT_EQ(AttachSpec(child, "world"), "sphere");

	EXPECT_GT(AppTestPeer::ModelChange(*app_), before);
	ASSERT_GE(Id(mjOBJ_BODY, "sphere"), 0);
	ExpectSurvivorDynamics();
	ASSERT_NE(mjs_findBody(child, "sphere"), nullptr) << "the caller's spec is not consumed";

	Detach("sphere");
	EXPECT_EQ(AttachSpec(child, "world"), "sphere") << "the same caller spec attaches again";

	mj_deleteSpec(child);
	Frames(3);
	EXPECT_GE(Id(mjOBJ_BODY, "sphere"), 0);
	ExpectSurvivorDynamics();
}

// A spec parsed from a file keeps finding that file's assets once Studio attaches its copy.
TEST_F(StudioAttach, AttachFromSpecLoadsMeshNextToSourceFile)
{
	SetDistinctDynamics();
	char error[1000] = "";
	mjSpec *child    = mj_parseXML((kCubeDir / "cube_mesh.xml").c_str(), nullptr, error, sizeof(error));
	ASSERT_NE(child, nullptr) << error;

	EXPECT_EQ(AttachSpec(child, "world"), "mesh_cube");

	mj_deleteSpec(child);
	EXPECT_GE(Id(mjOBJ_MESH, "cube_mesh"), 0);
	ExpectSurvivorDynamics();
}

TEST_F(StudioAttach, AttachFromSpecNullAndCollisionKeepPrior)
{
	SetDistinctDynamics();
	const Snapshot before = Snap();

	EXPECT_THROW(AttachSpec(nullptr, "world"), std::runtime_error);

	char error[1000] = "";
	mjSpec *clash    = mj_parseXMLString(R"(<mujoco><worldbody>
<body name="arm"><freejoint/><geom name="clash" type="sphere" size="0.1"/></body></worldbody></mujoco>)",
	                                     nullptr, error, sizeof(error));
	ASSERT_NE(clash, nullptr) << error;
	EXPECT_THROW(AttachSpec(clash, "world"), std::runtime_error);
	EXPECT_NE(mjs_findBody(clash, "arm"), nullptr) << "a refused spec stays the caller's, intact";
	mj_deleteSpec(clash);

	ExpectKept(before);
	EXPECT_EQ(Attach(kSphereXml, "world"), "sphere") << "the refusals did not poison the live spec";
}

TEST_F(StudioAttach, AttachDoesNotLoadNewPlugins)
{
	const auto names_of = [&] {
		std::vector<std::string> names;
		for (const auto &stat : core_.PluginStatistics()) {
			names.push_back(stat.name);
		}
		return names;
	};
	const auto names_before = names_of();
	ASSERT_FALSE(names_before.empty());
	const int loads_before = plugin_loads.load();
	const auto generation  = core_.plugin_generation().value();

	EXPECT_EQ(Attach(kSphereXml, "world"), "sphere");
	Frames(3);

	EXPECT_EQ(names_of(), names_before) << "no plugin for the attached content";
	EXPECT_EQ(plugin_loads.load() - loads_before, static_cast<int>(names_before.size()))
	    << "the startup set rebinds once, DoUpdate does not rebind again";
	EXPECT_EQ(core_.plugin_generation().value() - generation, 1u);
}

// Compile+swap can succeed while the attach-triggered plugin rebind fails Load. That must surface as Attach
// failure (not success); the installed model stays (no rollback).
TEST_F(StudioAttach, AttachReportsPluginLoadFailureAfterSwap)
{
	plugin_load_fail.store(true);
	std::string message;
	try {
		Attach(kSphereXml, "world");
		FAIL() << "Attach must report plugin Load failure";
	} catch (const std::runtime_error &e) {
		message = e.what();
	}
	plugin_load_fail.store(false);

	EXPECT_NE(message.find("plugin load failed after model swap"), std::string::npos) << message;
	EXPECT_NE(message.find("studio_attach_detach_test.load_counter"), std::string::npos) << message;
	EXPECT_NE(message.find("forced load failure"), std::string::npos) << message;
	EXPECT_EQ(message.find("prior model kept"), std::string::npos) << message;
	EXPECT_GE(Id(mjOBJ_BODY, "sphere"), 0) << "swap stays when plugin Load fails";
}

TEST_F(StudioAttach, AttachReappliesLastRuntimeOptions)
{
	auto applied = std::async(std::launch::async, [&] {
		return core_.ApplyRuntimeOptions({ { "timestep", mujoco_nexus::RuntimeOptionValue(0.004) } });
	});
	while (applied.wait_for(std::chrono::milliseconds(1)) != std::future_status::ready) {
		Frames(1);
	}
	ASSERT_TRUE(applied.get().ok());
	ASSERT_EQ(model()->opt.timestep, 0.004);

	EXPECT_EQ(Attach(kSphereXml, "world"), "sphere");
	EXPECT_EQ(model()->opt.timestep, 0.004) << "the XML says 0.002; the applied Runtime Option holds";
}

// A live model edit is only in the model; the attach must carry it into the spec it compiles from.
TEST_F(StudioAttach, AttachCarriesLiveModelEdit)
{
	mujoco_nexus::ModelEditBatch batch;
	batch.joint_edits.push_back({ "hinge", mujoco_nexus::ModelEditField::kDofArmature, 0.9 });
	const auto id = core_.SubmitModelEditBatch(batch);
	for (int i = 0; i < 20 && model()->dof_armature[0] != 0.9; ++i) {
		Frames(1);
	}
	ASSERT_EQ(model()->dof_armature[0], 0.9) << "the model edit was applied";
	ASSERT_TRUE(core_.PollModelEditBatch(id).has_value());

	EXPECT_EQ(Attach(kSphereXml, "world"), "sphere");
	EXPECT_EQ(model()->dof_armature[DofAdr("hinge")], 0.9);
}

// Attach only adds objects, so a survivor that cannot be keyed is the way to refuse it: the state would have to be
// guessed, and zero-filling a robot's pose is never acceptable.
TEST_F(StudioAttach, AttachRefusesJointOnUnnamedBody)
{
	LoadLiveModel(R"(<mujoco><worldbody>
<body pos="0 0 1"><joint type="hinge" axis="0 1 0"/><geom type="sphere" size="0.05"/></body>
</worldbody></mujoco>)");
	const Snapshot before = Snap();

	try {
		Attach(kSphereXml, "world");
		FAIL() << "an unkeyable survivor must refuse the attach";
	} catch (const std::runtime_error &e) {
		EXPECT_NE(std::string(e.what()).find("neither has its body"), std::string::npos) << e.what();
	}
	ExpectKept(before);
}

TEST_F(StudioAttach, AttachRefusesUnnamedActuatorOnTendon)
{
	LoadLiveModel(R"(<mujoco><worldbody>
<body name="b"><joint name="j" type="hinge" axis="0 1 0"/><geom type="sphere" size="0.05"/></body>
</worldbody><tendon><fixed name="t"><joint joint="j" coef="1"/></fixed></tendon>
<actuator><motor tendon="t"/></actuator></mujoco>)");
	const Snapshot before = Snap();

	try {
		Attach(kSphereXml, "world");
		FAIL() << "an unkeyable survivor must refuse the attach";
	} catch (const std::runtime_error &e) {
		EXPECT_NE(std::string(e.what()).find("matchable joint"), std::string::npos) << e.what();
	}
	ExpectKept(before);
}

// The remaining refusals need a staged spec that attach itself never produces, so they drive the same swap with a
// damaged copy of the live spec.
TEST_F(StudioAttach, SwapRefusesSurvivorWithoutCounterpart)
{
	SetDistinctDynamics();
	mjSpec *staged = StageCopy();
	ASSERT_NE(staged, nullptr);
	ASSERT_EQ(mjs_delete(staged, mjs_findBody(staged, "wheel")->element), 0);
	ExpectSwapRefused(staged, "has no counterpart");
}

TEST_F(StudioAttach, SwapRefusesSurvivorThatChangedType)
{
	SetDistinctDynamics();
	mjSpec *staged = StageCopy();
	ASSERT_NE(staged, nullptr);
	mjsJoint *hinge = mjs_asJoint(mjs_findElement(staged, mjOBJ_JOINT, "hinge"));
	ASSERT_NE(hinge, nullptr);
	hinge->type = mjJNT_SLIDE;
	ExpectSwapRefused(staged, "changed type");
}

TEST_F(StudioAttach, SwapRefusesActuatorThatChangedActivationState)
{
	SetDistinctDynamics();
	mjSpec *staged = StageCopy();
	ASSERT_NE(staged, nullptr);
	mjsActuator *motor = mjs_asActuator(mjs_findElement(staged, mjOBJ_ACTUATOR, "m"));
	ASSERT_NE(motor, nullptr);
	motor->dyntype = mjDYN_INTEGRATOR;
	ExpectSwapRefused(staged, "changed its activation state");
}

// Detach removes the body's subtree; every other joint and actuator keeps its state by name (ADR 2026-12-03-edd3 and
// 2026-12-03-2e58).
TEST_F(StudioAttach, DetachAttachedSphereRemovesBody)
{
	SetDistinctDynamics();
	const int nq = model()->nq;
	ASSERT_EQ(Attach(kSphereXml, "world"), "sphere");
	ASSERT_GE(Id(mjOBJ_BODY, "sphere"), 0);
	const std::uint64_t before = AppTestPeer::ModelChange(*app_);
	const auto generation      = core_.plugin_generation().value();

	Detach("sphere");

	EXPECT_GT(AppTestPeer::ModelChange(*app_), before) << "the model was replaced";
	EXPECT_EQ(core_.plugin_generation().value() - generation, 1u);
	EXPECT_LT(Id(mjOBJ_BODY, "sphere"), 0);
	EXPECT_LT(Id(mjOBJ_GEOM, "sphere_geom"), 0);
	EXPECT_EQ(model()->nq, nq) << "the free joint went with the body";
	ExpectSurvivorDynamics();
	EXPECT_EQ(Attach(kSphereXml, "world"), "sphere") << "the live spec is intact and the name is free again";
}

TEST_F(StudioAttach, DetachUnknownBodyKeepsPrior)
{
	SetDistinctDynamics();
	const Snapshot before = Snap();

	for (const char *name : { "no_such_body", "world", "" }) {
		try {
			Detach(name);
			FAIL() << "detaching '" << name << "' must throw";
		} catch (const std::runtime_error &e) {
			EXPECT_NE(std::string(e.what()).size(), 0u) << "the failure is loud";
		}
	}

	EXPECT_EQ(model(), before.model);
	EXPECT_EQ(AppTestPeer::ModelChange(*app_), before.change);
	EXPECT_EQ(core_.plugin_generation().value(), before.generation) << "no generation bump, no rebind";
	ExpectSurvivorDynamics();
	EXPECT_EQ(Attach(kSphereXml, "world"), "sphere") << "the refusals did not poison the live spec";
}

// Deleting an original robot body takes its whole subtree along: its joints and actuators vanish, nothing else moves.
TEST_F(StudioAttach, DetachRobotBodyDropsSubtreeAndKeepsSurvivors)
{
	LoadLiveModel(R"(<mujoco><worldbody>
<body name="a"><joint name="ja" type="hinge" axis="0 1 0"/><geom type="sphere" size="0.05"/></body>
<body name="b" pos="1 0 0"><joint type="hinge" axis="0 0 1"/><geom type="sphere" size="0.05"/>
  <body name="c" pos="0 0 1"><joint name="jc" type="slide" axis="0 0 1"/><geom type="sphere" size="0.05"/></body>
</body></worldbody>
<actuator><motor name="ma" joint="ja"/><motor name="mc" joint="jc"/><motor joint="ja" gear="2"/></actuator></mujoco>)");
	data()->qvel[0]                        = -0.3;
	data()->ctrl[Id(mjOBJ_ACTUATOR, "mc")] = 0.9;
	data()->ctrl[2]                        = -0.25;
	ASSERT_EQ(model()->nq, 3);
	ASSERT_EQ(model()->nu, 3);

	Detach("b");

	EXPECT_EQ(model()->nq, 1);
	EXPECT_EQ(model()->nu, 2);
	EXPECT_LT(Id(mjOBJ_BODY, "c"), 0) << "descendants go with the body";
	EXPECT_LT(Id(mjOBJ_JOINT, "jc"), 0);
	EXPECT_LT(Id(mjOBJ_ACTUATOR, "mc"), 0) << "an actuator of the removed subtree goes with it";
	EXPECT_EQ(data()->qpos[0], 0.7);
	EXPECT_EQ(data()->qvel[0], -0.3);
	EXPECT_EQ(data()->ctrl[Id(mjOBJ_ACTUATOR, "ma")], 0.4);
	EXPECT_EQ(data()->ctrl[1], -0.25) << "the unnamed actuator of a survivor keeps its state";
	EXPECT_EQ(data()->time, 3.25);
}

// Deleting "b" also deletes the tendon through its site and the actuator on that tendon; the survivor actuator keeps
// its ctrl.
TEST_F(StudioAttach, DetachBodyOfSpatialTendonDropsTendonActuator)
{
	LoadTwoBodies(R"(<tendon><spatial name="ts"><site site="sa"/><site site="sb"/></spatial></tendon>
<actuator><motor name="ma" joint="ja"/><motor name="mt" tendon="ts"/></actuator>)");
	data()->qvel[0] = -0.3;
	ASSERT_EQ(model()->nu, 2);
	ASSERT_EQ(model()->ntendon, 1);

	Detach("b");

	EXPECT_EQ(model()->ntendon, 0);
	EXPECT_LT(Id(mjOBJ_ACTUATOR, "mt"), 0) << "the actuator on the tendon goes with it";
	ASSERT_EQ(model()->nu, 1);
	EXPECT_EQ(data()->ctrl[Id(mjOBJ_ACTUATOR, "ma")], 0.4);
	EXPECT_EQ(data()->qpos[QposAdr("ja")], 0.7);
	EXPECT_EQ(data()->qvel[DofAdr("ja")], -0.3);
	EXPECT_EQ(data()->time, 3.25);
}

// The fixed tendon wraps the surviving joint too: the survivor's pose must come through the removal untouched.
TEST_F(StudioAttach, DetachBodyOfFixedTendonKeepsSurvivingJoint)
{
	LoadTwoBodies(R"(<tendon><fixed name="tf"><joint joint="ja" coef="1"/><joint joint="jb" coef="1"/></fixed></tendon>
<actuator><motor name="ma" joint="ja"/><motor name="mt" tendon="tf"/></actuator>)");
	data()->qvel[0] = -0.3;
	ASSERT_EQ(model()->ntendon, 1);

	Detach("b");

	EXPECT_EQ(model()->ntendon, 0);
	EXPECT_LT(Id(mjOBJ_JOINT, "jb"), 0);
	EXPECT_LT(Id(mjOBJ_ACTUATOR, "mt"), 0);
	ASSERT_EQ(model()->nu, 1);
	EXPECT_EQ(data()->qpos[QposAdr("ja")], 0.7);
	EXPECT_EQ(data()->qvel[DofAdr("ja")], -0.3);
	EXPECT_EQ(data()->ctrl[Id(mjOBJ_ACTUATOR, "ma")], 0.4);
}

// Site transmissions: "msite" drives a site of the removed body, "mref" a surviving site relative to the removed
// body's site (its reference site), "msa" only survivors.
TEST_F(StudioAttach, DetachBodyWithSiteActuatorsDropsThemAndKeepsSurvivor)
{
	LoadTwoBodies(R"(<actuator><motor name="ma" joint="ja"/>
<motor name="msite" site="sb" gear="1 0 0 0 0 0"/>
<motor name="mref" site="sa" refsite="sb" gear="0 1 0 0 0 0"/>
<motor name="msa" site="sa" gear="0 0 1 0 0 0"/></actuator>)");
	data()->ctrl[Id(mjOBJ_ACTUATOR, "msa")] = -0.6;
	ASSERT_EQ(model()->nu, 4);

	Detach("b");

	EXPECT_LT(Id(mjOBJ_ACTUATOR, "msite"), 0) << "the actuator on a site of the removed body goes with it";
	EXPECT_LT(Id(mjOBJ_ACTUATOR, "mref"), 0) << "so does one whose reference site is removed";
	ASSERT_EQ(model()->nu, 2);
	EXPECT_EQ(data()->ctrl[Id(mjOBJ_ACTUATOR, "ma")], 0.4);
	EXPECT_EQ(data()->ctrl[Id(mjOBJ_ACTUATOR, "msa")], -0.6);
	EXPECT_EQ(data()->qpos[QposAdr("ja")], 0.7);
}

// Only what belongs to the removed subtree may vanish: a survivor without counterpart still refuses the swap.
TEST_F(StudioAttach, SwapRefusesMissingSurvivorOutsideRemovedBodies)
{
	SetDistinctDynamics();
	mjSpec *staged = StageCopy();
	ASSERT_NE(staged, nullptr);
	ASSERT_EQ(mjs_delete(staged, mjs_findBody(staged, "wheel")->element), 0);
	ExpectSwapRefused(staged, "has no counterpart", { "arm" });
}

TEST_F(StudioAttach, SwapRefusesRemovedBodyThatIsNotInRunningModel)
{
	SetDistinctDynamics();
	mjSpec *staged = StageCopy();
	ASSERT_NE(staged, nullptr);
	ExpectSwapRefused(staged, "no_such_body", { "no_such_body" });
}

} // namespace
