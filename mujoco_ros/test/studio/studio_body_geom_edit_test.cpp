// Body and geom edits through MiddlewareCore on a real Studio App with the mujoco_ros adapter attached. A request is
// checked whole first, then applied as spec edit (geom type/size), model edit batch (mass, friction) and data writes
// (free-joint pose/twist), in that order; a request that cannot be applied changes nothing.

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
using mujoco_nexus::BodyStateEdit;
using mujoco_nexus::GeomPropertiesEdit;
using Pose  = std::array<double, 7>;
using Twist = std::array<double, 6>;
using Vec3  = std::array<double, 3>;

// "box" is the free body, "arm" hangs on a hinge, "post" is welded to the world (no joint).
// "rod" is a fromto capsule: the compiler owns its size, so a size edit must refuse.
constexpr char kModelXml[] = R"(<mujoco><option timestep="0.002"/><worldbody>
<body name="box" pos="0 0 1"><freejoint name="box_free"/>
  <geom name="box_geom" type="box" size="0.1 0.1 0.1" mass="2" friction="0.8 0.01 0.002"/></body>
<body name="arm" pos="1 0 0"><joint name="hinge" type="hinge" axis="0 1 0"/>
  <geom name="link" type="capsule" size="0.05 0.2" mass="1"/></body>
<body name="post" pos="-1 0 0"><geom name="post_geom" type="sphere" size="0.05"/></body>
<body name="rod" pos="0 1 0"><geom name="rod_geom" type="capsule" fromto="0 0 0 0.3 0 0" size="0.02" mass="1"
  friction="0.4 0.01 0.001"/></body>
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

class StudioBodyGeomEdit : public ::testing::Test
{
protected:
	void SetUp() override
	{
		ASSERT_EQ(setenv("HOME", TEST_STUDIO_HOME, 1), 0);
		static int counter = 0;
		dir_               = fs::temp_directory_path() /
		       ("studio_body_geom_" + std::to_string(getpid()) + "_" + std::to_string(counter++));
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

	// Core calls wait for Studio, and Studio only runs here, so the request goes off-thread while frames run.
	template <typename Request>
	auto Run(Request request)
	{
		auto pending = std::async(std::launch::async, std::move(request));
		for (int i = 0; i < 2000 && pending.wait_for(std::chrono::milliseconds(1)) != std::future_status::ready; ++i) {
			Frames(1);
		}
		return pending.get();
	}

	void SetBody(const BodyStateEdit &edit)
	{
		Run([&] { core_.SetBodyState(edit, ""); });
	}
	mujoco_nexus::BodyState GetBody(const std::string &name)
	{
		return Run([&] { return core_.GetBodyState(name, ""); });
	}
	void SetGeom(const GeomPropertiesEdit &edit)
	{
		Run([&] { core_.SetGeomProperties(edit, ""); });
	}
	mujoco_nexus::GeomProperties GetGeom(const std::string &name)
	{
		return Run([&] { return core_.GetGeomProperties(name, ""); });
	}

	mjModel *model() { return AppTestPeer::Model(*app_); }
	mjData *data() { return AppTestPeer::Data(*app_); }
	int Id(mjtObj type, const char *name) { return mj_name2id(model(), type, name); }
	int QposAdr(const char *joint) { return model()->jnt_qposadr[Id(mjOBJ_JOINT, joint)]; }
	int DofAdr(const char *joint) { return model()->jnt_dofadr[Id(mjOBJ_JOINT, joint)]; }

	// What a refused request must leave alone.
	struct Snapshot
	{
		mjModel *model;
		std::uint64_t plugin_generation;
		double box_mass;
		double box_friction[3];
		int box_geom_type;
		std::vector<double> qpos;
	};
	Snapshot Snap()
	{
		Snapshot s{ model(), core_.plugin_generation().value(), model()->body_mass[Id(mjOBJ_BODY, "box")], {}, 0, {} };
		const int g = Id(mjOBJ_GEOM, "box_geom");
		for (int i = 0; i < 3; ++i) {
			s.box_friction[i] = model()->geom_friction[3 * g + i];
		}
		s.box_geom_type = model()->geom_type[g];
		s.qpos.assign(data()->qpos, data()->qpos + model()->nq);
		return s;
	}
	void ExpectUnchanged(const Snapshot &before)
	{
		EXPECT_EQ(model(), before.model) << "the prior model stays";
		EXPECT_EQ(core_.plugin_generation().value(), before.plugin_generation) << "no recompile, no rebind";
		EXPECT_EQ(model()->body_mass[Id(mjOBJ_BODY, "box")], before.box_mass);
		const int g = Id(mjOBJ_GEOM, "box_geom");
		for (int i = 0; i < 3; ++i) {
			EXPECT_EQ(model()->geom_friction[3 * g + i], before.box_friction[i]);
		}
		EXPECT_EQ(model()->geom_type[g], before.box_geom_type);
		for (int i = 0; i < model()->nq; ++i) {
			EXPECT_EQ(data()->qpos[i], before.qpos[static_cast<std::size_t>(i)]) << "qpos " << i;
		}
	}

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

TEST_F(StudioBodyGeomEdit, SetBodyPoseOnFreeJoint)
{
	BodyStateEdit edit;
	edit.body  = "box";
	edit.pose  = Pose{ 1.0, 2.0, 3.0, 0.0, 1.0, 0.0, 0.0 };
	edit.twist = Twist{ 0.1, 0.2, 0.3, 0.4, 0.5, 0.6 };
	SetBody(edit);

	const int qadr = QposAdr("box_free");
	const int dadr = DofAdr("box_free");
	for (int i = 0; i < 7; ++i) {
		EXPECT_EQ(data()->qpos[qadr + i], (*edit.pose)[static_cast<std::size_t>(i)]) << "qpos " << i;
	}
	for (int i = 0; i < 6; ++i) {
		EXPECT_EQ(data()->qvel[dadr + i], (*edit.twist)[static_cast<std::size_t>(i)]) << "qvel " << i;
	}
	// Paused, so nothing else refreshes the derived pose before a viewer reads it.
	EXPECT_EQ(data()->xpos[3 * Id(mjOBJ_BODY, "box") + 2], 3.0);

	// A geom name addresses its parent body.
	BodyStateEdit by_geom;
	by_geom.body = "box_geom";
	by_geom.pose = Pose{ -1.0, 0.0, 0.5, 1.0, 0.0, 0.0, 0.0 };
	SetBody(by_geom);
	EXPECT_EQ(data()->qpos[qadr], -1.0);
}

TEST_F(StudioBodyGeomEdit, ResetQposWinsOverPoseAndKeepsTwistOnlyWhenSet)
{
	BodyStateEdit move;
	move.body  = "box";
	move.pose  = Pose{ 1.0, 2.0, 3.0, 1.0, 0.0, 0.0, 0.0 };
	move.twist = Twist{ 1.0, 1.0, 1.0, 1.0, 1.0, 1.0 };
	SetBody(move);

	BodyStateEdit reset;
	reset.body       = "box";
	reset.pose       = Pose{ 9.0, 9.0, 9.0, 1.0, 0.0, 0.0, 0.0 };
	reset.reset_qpos = true;
	SetBody(reset);

	const int qadr = QposAdr("box_free");
	const int dadr = DofAdr("box_free");
	for (int i = 0; i < 7; ++i) {
		EXPECT_EQ(data()->qpos[qadr + i], model()->qpos0[qadr + i]) << "qpos " << i;
	}
	for (int i = 0; i < 6; ++i) {
		EXPECT_EQ(data()->qvel[dadr + i], 0.0) << "reset zeroes the twist unless one is given";
	}

	reset.twist = Twist{ 0.0, 0.0, 0.0, 0.0, 0.0, 2.0 };
	SetBody(reset);
	EXPECT_EQ(data()->qvel[dadr + 5], 2.0);
}

TEST_F(StudioBodyGeomEdit, SetBodyPoseOnNonFreeRefused)
{
	const Snapshot before = Snap();

	BodyStateEdit hinge;
	hinge.body = "arm";
	hinge.pose = Pose{ 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0 };
	EXPECT_THROW(SetBody(hinge), std::invalid_argument);

	BodyStateEdit no_joint;
	no_joint.body  = "post";
	no_joint.twist = Twist{ 0.0, 0.0, 0.0, 0.0, 0.0, 1.0 };
	EXPECT_THROW(SetBody(no_joint), std::invalid_argument);

	BodyStateEdit reset;
	reset.body       = "arm";
	reset.reset_qpos = true;
	EXPECT_THROW(SetBody(reset), std::invalid_argument);

	BodyStateEdit unknown;
	unknown.body = "nobody";
	unknown.mass = 1.0;
	EXPECT_THROW(SetBody(unknown), std::invalid_argument);

	BodyStateEdit bad_pose;
	bad_pose.body = "box";
	bad_pose.pose = Pose{ 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 };
	EXPECT_THROW(SetBody(bad_pose), std::invalid_argument) << "a zero quaternion is no orientation";

	ExpectUnchanged(before);
}

TEST_F(StudioBodyGeomEdit, SetBodyMassRoundTrip)
{
	BodyStateEdit move;
	move.body = "box";
	move.pose = Pose{ 0.5, 0.25, 2.0, 1.0, 0.0, 0.0, 0.0 };
	SetBody(move);

	BodyStateEdit edit;
	edit.body = "box_geom"; // addressed through its geom
	edit.mass = 3.5;
	SetBody(edit);

	EXPECT_EQ(model()->body_mass[Id(mjOBJ_BODY, "box")], 3.5);
	const auto state = GetBody("box");
	EXPECT_EQ(state.mass, 3.5);
	EXPECT_EQ(state.name, "box");
	EXPECT_EQ(data()->qpos[QposAdr("box_free") + 2], 2.0) << "the mass edit must not reset the pose to qpos0";
}

TEST_F(StudioBodyGeomEdit, GetBodyStateMatchesLegacyRules)
{
	data()->qpos[QposAdr("hinge")] = 0.3;
	data()->qvel[DofAdr("hinge")]  = 0.5;
	const int qadr                 = QposAdr("box_free");
	const int dadr                 = DofAdr("box_free");
	data()->qpos[qadr]             = 0.75;
	data()->qvel[dadr + 1]         = -0.25;
	mj_forward(model(), data());

	// One free joint: the joint's own coordinates.
	const auto free_body = GetBody("box");
	EXPECT_EQ(free_body.name, "box");
	for (int i = 0; i < 7; ++i) {
		EXPECT_EQ(free_body.pose[static_cast<std::size_t>(i)], data()->qpos[qadr + i]) << "pose " << i;
	}
	for (int i = 0; i < 6; ++i) {
		EXPECT_EQ(free_body.twist[static_cast<std::size_t>(i)], data()->qvel[dadr + i]) << "twist " << i;
	}
	EXPECT_EQ(free_body.mass, model()->body_mass[Id(mjOBJ_BODY, "box")]);

	// Any other body: Cartesian position, orientation and center-of-mass velocity.
	const int arm       = Id(mjOBJ_BODY, "arm");
	const auto non_free = GetBody("arm");
	for (int i = 0; i < 3; ++i) {
		EXPECT_EQ(non_free.pose[static_cast<std::size_t>(i)], data()->xpos[3 * arm + i]) << "xpos " << i;
	}
	for (int i = 0; i < 4; ++i) {
		EXPECT_EQ(non_free.pose[static_cast<std::size_t>(3 + i)], data()->xquat[4 * arm + i]) << "xquat " << i;
	}
	for (int i = 0; i < 6; ++i) {
		EXPECT_EQ(non_free.twist[static_cast<std::size_t>(i)], data()->cvel[6 * arm + i]) << "cvel " << i;
	}
	EXPECT_NE(non_free.twist[1], 0.0) << "the hinge velocity must show";

	// A body without joints reads the same way, and a geom name answers for its parent body.
	EXPECT_EQ(GetBody("post").pose[0], -1.0);
	EXPECT_EQ(GetBody("link").name, "arm");

	EXPECT_THROW(GetBody("nobody"), std::invalid_argument);
	EXPECT_THROW(GetBody(""), std::invalid_argument);
}

TEST_F(StudioBodyGeomEdit, SetGeomTypeThenFrictionSameRequest)
{
	BodyStateEdit move;
	move.body = "box";
	move.pose = Pose{ 0.5, 0.25, 2.0, 1.0, 0.0, 0.0, 0.0 };
	SetBody(move);
	const mjModel *old_model    = model();
	const std::uint64_t old_gen = core_.plugin_generation().value();

	GeomPropertiesEdit edit;
	edit.geom      = "box_geom";
	edit.type      = mjGEOM_SPHERE;
	edit.size      = Vec3{ 0.15, 0.15, 0.15 };
	edit.friction  = Vec3{ 0.5, 0.02, 0.003 };
	edit.body_mass = 3.5;
	SetGeom(edit);

	EXPECT_NE(model(), old_model) << "the type went through a recompile";
	EXPECT_EQ(core_.plugin_generation().value() - old_gen, 1u) << "one recompile for the whole request";
	const int g = Id(mjOBJ_GEOM, "box_geom");
	EXPECT_EQ(model()->geom_type[g], mjGEOM_SPHERE);
	EXPECT_EQ(model()->geom_size[3 * g], 0.15);
	EXPECT_EQ(model()->geom_friction[3 * g], 0.5);
	EXPECT_EQ(model()->geom_friction[3 * g + 1], 0.02);
	EXPECT_EQ(model()->geom_friction[3 * g + 2], 0.003);
	EXPECT_EQ(model()->body_mass[Id(mjOBJ_BODY, "box")], 3.5) << "the batch lands on the recompiled model";
	EXPECT_EQ(data()->qpos[QposAdr("box_free") + 2], 2.0) << "running state carried over";
}

TEST_F(StudioBodyGeomEdit, RefusedSpecEditLeavesFrictionAndMassUntouched)
{
	const Snapshot before = Snap();

	GeomPropertiesEdit edit;
	edit.geom      = "box_geom";
	edit.type      = mjGEOM_SPHERE;
	edit.size      = Vec3{ 0.0, 0.0, 0.0 }; // does not compile
	edit.friction  = Vec3{ 0.5, 0.02, 0.003 };
	edit.body_mass = 3.5;
	EXPECT_THROW(SetGeom(edit), std::runtime_error);

	// The spec stage comes first: its refusal must keep the batch from ever running.
	ExpectUnchanged(before);
}

TEST_F(StudioBodyGeomEdit, SpecEditKeepsEarlierBatchEdits)
{
	BodyStateEdit mass;
	mass.body = "box";
	mass.mass = 3.5;
	SetBody(mass);

	GeomPropertiesEdit edit;
	edit.geom = "box_geom";
	edit.type = mjGEOM_SPHERE;
	SetGeom(edit);

	EXPECT_EQ(model()->geom_type[Id(mjOBJ_GEOM, "box_geom")], mjGEOM_SPHERE);
	EXPECT_EQ(model()->body_mass[Id(mjOBJ_BODY, "box")], 3.5) << "the recompile must not revert the live mass edit";
}

TEST_F(StudioBodyGeomEdit, GetGeomPropertiesRoundTrip)
{
	const auto before = GetGeom("box_geom");
	EXPECT_EQ(before.type, mjGEOM_BOX);
	EXPECT_EQ(before.body_mass, 2.0);
	EXPECT_EQ(before.friction[0], 0.8);
	EXPECT_EQ(before.size[2], 0.1);

	GeomPropertiesEdit edit;
	edit.geom      = "box_geom";
	edit.size      = Vec3{ 0.2, 0.3, 0.4 };
	edit.friction  = Vec3{ 0.6, 0.03, 0.004 };
	edit.body_mass = 1.5;
	SetGeom(edit);

	const auto after = GetGeom("box_geom");
	EXPECT_EQ(after.type, mjGEOM_BOX);
	EXPECT_EQ(after.body_mass, 1.5);
	EXPECT_EQ(after.friction, *edit.friction);
	EXPECT_EQ(after.size, *edit.size);

	EXPECT_THROW(GetGeom("nogeom"), std::invalid_argument);
	EXPECT_THROW(GetGeom("box"), std::invalid_argument) << "a body is not a geom";
}

TEST_F(StudioBodyGeomEdit, FromtoGeomSizeRefuseLeavesFrictionUntouched)
{
	const int g              = Id(mjOBJ_GEOM, "rod_geom");
	const double size0       = model()->geom_size[3 * g];
	const double friction0   = model()->geom_friction[3 * g];
	const mjModel *old_model = model();

	GeomPropertiesEdit edit;
	edit.geom     = "rod_geom";
	edit.size     = Vec3{ 0.05, 0.0, 0.0 };
	edit.friction = Vec3{ 0.9, 0.02, 0.002 };
	try {
		SetGeom(edit);
		FAIL() << "expected runtime_error for a fromto size edit";
	} catch (const std::runtime_error &e) {
		EXPECT_NE(std::string(e.what()).find("fromto"), std::string::npos) << e.what();
	}

	EXPECT_EQ(model(), old_model) << "a refused fromto size edit must not recompile";
	EXPECT_EQ(model()->geom_size[3 * g], size0);
	EXPECT_EQ(model()->geom_friction[3 * g], friction0) << "friction must not land when size was refused";
}

TEST_F(StudioBodyGeomEdit, UnsupportedFlagFailsLoudWithNoPartialApply)
{
	const Snapshot before = Snap();

	// A valid mass next to a pose the body cannot take: nothing of it may land.
	BodyStateEdit mixed;
	mixed.body = "arm";
	mixed.mass = 7.0;
	mixed.pose = Pose{ 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0 };
	EXPECT_THROW(SetBody(mixed), std::invalid_argument);
	EXPECT_EQ(model()->body_mass[Id(mjOBJ_BODY, "arm")], 1.0);

	BodyStateEdit empty;
	empty.body = "box";
	EXPECT_THROW(SetBody(empty), std::invalid_argument) << "a request that asks for nothing is a client bug";

	GeomPropertiesEdit friction_and_mesh;
	friction_and_mesh.geom     = "box_geom";
	friction_and_mesh.friction = Vec3{ 0.1, 0.1, 0.1 };
	friction_and_mesh.type     = mjGEOM_MESH; // needs a mesh asset the geom does not have
	EXPECT_THROW(SetGeom(friction_and_mesh), std::invalid_argument);

	GeomPropertiesEdit bad_type;
	bad_type.geom     = "box_geom";
	bad_type.friction = Vec3{ 0.1, 0.1, 0.1 };
	bad_type.type     = 999;
	EXPECT_THROW(SetGeom(bad_type), std::invalid_argument);

	GeomPropertiesEdit negative_friction;
	negative_friction.geom     = "box_geom";
	negative_friction.type     = mjGEOM_SPHERE;
	negative_friction.friction = Vec3{ -0.1, 0.1, 0.1 };
	EXPECT_THROW(SetGeom(negative_friction), std::invalid_argument) << "the batch check runs before the recompile";

	GeomPropertiesEdit negative_size;
	negative_size.geom     = "box_geom";
	negative_size.friction = Vec3{ 0.1, 0.1, 0.1 };
	negative_size.size     = Vec3{ -0.1, 0.1, 0.1 };
	EXPECT_THROW(SetGeom(negative_size), std::invalid_argument);

	GeomPropertiesEdit empty_geom;
	empty_geom.geom = "box_geom";
	EXPECT_THROW(SetGeom(empty_geom), std::invalid_argument);

	GeomPropertiesEdit unknown;
	unknown.geom     = "nogeom";
	unknown.friction = Vec3{ 0.1, 0.1, 0.1 };
	EXPECT_THROW(SetGeom(unknown), std::invalid_argument);

	ExpectUnchanged(before);
}

} // namespace
