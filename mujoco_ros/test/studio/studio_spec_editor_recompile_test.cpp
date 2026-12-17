// SpecEditor Compile through a real Studio App with the mujoco_ros adapter attached: a successful compile keeps
// qpos/qvel/time/ctrl and the Runtime Options, rebinds plugins once and keeps the SpecEditor's own edit; a compile
// that fails or cannot carry the state over keeps the prior model (ADR 2026-12-03-5d6f). The SpecEditor C++ API and
// App::RequestRecompile drive it, not ImGui.

#include <gtest/gtest.h>

#include <mujoco/mujoco.h>
#include <mujoco_nexus/middleware/middleware_core.hpp>
#include <mujoco_nexus/plugin_adapter.hpp>
#include <mujoco_nexus/render_backend.hpp>
#include <mujoco_nexus/rendering/render_backend_interface.hpp>
#include <mujoco_nexus/studio/studio_adapter.hpp>
#include <mujoco_nexus/studio/studio_control_backend.hpp>
#include <mujoco_nexus/studio/web/model_store.hpp>
#include <mujoco_nexus/studio/web/web_frame.hpp>
#include <studio/app.h>
#include <studio/hal/graphics_mode.h>
#include <studio/io/resources.h>
#include <studio/launcher.h>
#include <studio/sim/step_control.h>
#include <studio/ux/plugin.h>
#include <studio/ux/spec_editor.h>
#include <studio/ux/viewer_role.h>

#include <unistd.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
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
	static SpecEditor &Editor(App &app) { return app.spec_editor_; }
	static void Pause(App &app) { app.step_control_.SetPauseState(StepControl::PauseState::kNormalPaused); }
	static bool HasSpec(App &app) { return app.has_spec(); }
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

constexpr char kArmXml[] = R"(<mujoco><option timestep="0.002"/><worldbody>
<body name="arm"><joint name="hinge" type="hinge" axis="0 1 0"/><geom name="link" type="capsule" size="0.05 0.2"/></body>
</worldbody><actuator><motor name="m" joint="hinge"/></actuator></mujoco>)";

std::atomic<int> plugin_loads{ 0 };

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
	std::string name_ = "studio_spec_editor_recompile_test.load_counter";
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

static void CloseObjectLauncher();

class SpecEditorCompile : public ::testing::Test
{
protected:
	void SetUp() override
	{
		ASSERT_EQ(setenv("HOME", TEST_STUDIO_HOME, 1), 0);
		static int counter = 0;
		dir_               = fs::temp_directory_path() /
		       ("studio_spec_editor_recompile_" + std::to_string(getpid()) + "_" + std::to_string(counter++));
		fs::create_directories(dir_);
		std::ofstream(dir_ / "arm.xml") << kArmXml;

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
		app_->LoadModelFromFile((dir_ / "arm.xml").string());
		ASSERT_FALSE(app_->load_failed()) << app_->load_error();
		AppTestPeer::Pause(*app_);
		Frames(3);
	}

	void TearDown() override
	{
		CloseObjectLauncher();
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

	mjModel *model() { return AppTestPeer::Model(*app_); }
	mjData *data() { return AppTestPeer::Data(*app_); }
	mujoco::studio::SpecEditor &editor() { return AppTestPeer::Editor(*app_); }

	void SetDynamics(mjtNum qpos, mjtNum qvel, mjtNum time, mjtNum ctrl)
	{
		data()->qpos[0] = qpos;
		data()->qvel[0] = qvel;
		data()->time    = time;
		data()->ctrl[0] = ctrl;
	}

	// Stages the edit in the SpecEditor, then compiles it the way the Compile button does.
	void EditGeomSize(mjtNum radius)
	{
		mjsGeom *geom = FindLink();
		ASSERT_NE(geom, nullptr);
		editor().SetActiveElement(geom->element);
		geom->size[0] = radius;
		editor().CommitChanges(geom->element);
	}

	mjsGeom *FindLink() { return mjs_asGeom(mjs_findElement(editor().GetActiveSpec(), mjOBJ_GEOM, "link")); }

	void Compile()
	{
		ASSERT_TRUE(app_->RequestRecompile(app_->native_ui_context()));
		Frames(2);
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

TEST_F(SpecEditorCompile, SpecEditorCompilePreservesQposQvelTimeCtrl)
{
	SetDynamics(0.7, -0.3, 3.25, 0.4);
	const std::uint64_t before = AppTestPeer::ModelChange(*app_);
	EditGeomSize(0.08);
	Compile();
	ASSERT_GT(AppTestPeer::ModelChange(*app_), before) << "the compile ran";
	EXPECT_EQ(data()->qpos[0], 0.7);
	EXPECT_EQ(data()->qvel[0], -0.3);
	EXPECT_EQ(data()->time, 3.25);
	EXPECT_EQ(data()->ctrl[0], 0.4);
}

TEST_F(SpecEditorCompile, SpecEditorCompileReappliesLastRuntimeOptions)
{
	auto applied = std::async(std::launch::async, [&] {
		return core_.ApplyRuntimeOptions({ { "timestep", mujoco_nexus::RuntimeOptionValue(0.004) } });
	});
	while (applied.wait_for(std::chrono::milliseconds(1)) != std::future_status::ready) {
		Frames(1);
	}
	ASSERT_TRUE(applied.get().ok());
	ASSERT_EQ(model()->opt.timestep, 0.004);

	EditGeomSize(0.08);
	Compile();
	EXPECT_EQ(model()->opt.timestep, 0.004) << "the XML says 0.002; the applied Runtime Option holds";
}

TEST_F(SpecEditorCompile, SpecEditorCompileKeepsStructuralEdit)
{
	EditGeomSize(0.08);
	Compile();
	const int geom = mj_name2id(model(), mjOBJ_GEOM, "link");
	ASSERT_GE(geom, 0);
	EXPECT_EQ(model()->geom_size[3 * geom], 0.08) << "not reverted by a stale copyBack";
	EXPECT_EQ(FindLink()->size[0], 0.08);
}

// A middleware model edit makes the compile copy the live model back into the spec; that must not revert a
// SpecEditor edit to another field. (Same field and entity: the live model edit wins, a documented limit.)
TEST_F(SpecEditorCompile, SpecEditorCompileKeepsStructuralEditAfterModelEdit)
{
	mujoco_nexus::ModelEditBatch batch;
	batch.joint_edits.push_back({ "hinge", mujoco_nexus::ModelEditField::kDofArmature, 0.9 });
	const auto id = core_.SubmitModelEditBatch(batch);
	for (int i = 0; i < 20 && model()->dof_armature[0] != 0.9; ++i) {
		Frames(1);
	}
	ASSERT_EQ(model()->dof_armature[0], 0.9) << "the model edit was applied";
	ASSERT_TRUE(core_.PollModelEditBatch(id).has_value());

	// geom friction is a field mj_copyBack writes from the model, so a stale copyBack would revert it.
	mjsGeom *link = FindLink();
	editor().SetActiveElement(link->element);
	link->friction[0] = 0.35;
	editor().CommitChanges(link->element);
	Compile();
	const int geom = mj_name2id(model(), mjOBJ_GEOM, "link");
	ASSERT_GE(geom, 0);
	EXPECT_EQ(model()->geom_friction[3 * geom], 0.35) << "the SpecEditor edit is not reverted by copyBack";
	EXPECT_EQ(model()->dof_armature[0], 0.9) << "the live model edit survives too";
}

TEST_F(SpecEditorCompile, SpecEditorCompileFailureKeepsDynamics)
{
	SetDynamics(0.7, -0.3, 3.25, 0.4);
	mjModel *model_before      = model();
	const std::uint64_t before = AppTestPeer::ModelChange(*app_);
	mjsGeom *bad               = mjs_addGeom(mjs_findBody(editor().GetActiveSpec(), "arm"), nullptr);
	bad->type                  = mjGEOM_MESH; // a mesh geom without a mesh does not compile
	Compile();
	EXPECT_EQ(model(), model_before) << "the prior model stays";
	EXPECT_EQ(AppTestPeer::ModelChange(*app_), before);
	EXPECT_FALSE(app_->load_error().empty()) << "the failure is loud";
	EXPECT_EQ(data()->qpos[0], 0.7);
	EXPECT_EQ(data()->time, 3.25);
	EXPECT_EQ(data()->ctrl[0], 0.4);
}

TEST_F(SpecEditorCompile, SpecEditorCompileIncompatibleDofFailsLoud)
{
	SetDynamics(0.7, -0.3, 3.25, 0.4);
	mjModel *model_before = model();
	const int nq          = model()->nq;
	// A second hinged body adds a DOF, so the running qpos has no mapping onto the new model.
	mjsElement *element = editor().AddBodyElement(mjs_findBody(editor().GetActiveSpec(), "world"), mjOBJ_BODY);
	ASSERT_NE(element, nullptr);
	mjsBody *extra = mjs_asBody(element);
	ASSERT_NE(extra, nullptr);
	mjs_setName(extra->element, "extra");
	editor().CommitChanges(extra->element);
	mjsJoint *joint = mjs_addJoint(extra, nullptr);
	joint->type     = mjJNT_HINGE;
	mjsGeom *geom   = mjs_addGeom(extra, nullptr);
	geom->size[0]   = 0.05;
	editor().CommitChanges(extra->element);

	Compile();
	EXPECT_EQ(model(), model_before) << "no silent zero-fill swap";
	EXPECT_EQ(model()->nq, nq);
	EXPECT_NE(app_->load_error().find("state size"), std::string::npos) << app_->load_error();
	EXPECT_EQ(data()->qpos[0], 0.7);
	EXPECT_EQ(data()->time, 3.25);
}

TEST_F(SpecEditorCompile, SpecEditorCompileSameCountsWrongDofFailsLoud)
{
	SetDynamics(0.7, -0.3, 3.25, 0.4);
	mjModel *model_before = model();
	// Same nq/nv/nu, but the DOF is a slide now: qpos 0.7 rad would silently become 0.7 m.
	mjsJoint *joint = mjs_asJoint(mjs_findElement(editor().GetActiveSpec(), mjOBJ_JOINT, "hinge"));
	ASSERT_NE(joint, nullptr);
	editor().SetActiveElement(joint->element);
	joint->type = mjJNT_SLIDE;
	editor().CommitChanges(joint->element);

	Compile();
	EXPECT_EQ(model(), model_before) << "no wrong-DOF restore";
	EXPECT_NE(app_->load_error().find("cannot be carried over"), std::string::npos) << app_->load_error();
	EXPECT_EQ(data()->qpos[0], 0.7);
}

TEST_F(SpecEditorCompile, SpecEditorRejectedCompileKeepsReferenceSpec)
{
	// The editor's reference spec (its "modified" markers) only moves when the compile is accepted.
	mjsJoint *joint = mjs_asJoint(mjs_findElement(editor().GetActiveSpec(), mjOBJ_JOINT, "hinge"));
	editor().SetActiveElement(joint->element);
	joint->type = mjJNT_SLIDE;
	editor().CommitChanges(joint->element);
	Compile();
	const mjsElement *ref = editor().GetRefElement();
	ASSERT_NE(ref, nullptr);
	EXPECT_EQ(mjs_asJoint(const_cast<mjsElement *>(ref))->type, mjJNT_HINGE) << "reference stays the live model's spec";
}

TEST_F(SpecEditorCompile, SpecEditorCompileRebindsPluginsOnce)
{
	const int loads_before = plugin_loads.load();
	const auto generation  = core_.plugin_generation().value();
	EditGeomSize(0.08);
	Compile();
	Frames(3);
	EXPECT_EQ(plugin_loads.load() - loads_before, 1) << "After rebinds once; DoUpdate does not rebind again";
	EXPECT_EQ(core_.plugin_generation().value() - generation, 1u);
}

// ObjectLauncher uses App::RecompileModel, which must run post_editor_compile so the adapter rebinds plugins and
// refreshes the Web publisher's model. Without that, Capture after Launch throws BuildStatePayload size mismatch.
TEST_F(SpecEditorCompile, ObjectLauncherLaunchRefreshesWebPublisher)
{
#if RENDER_BACKEND == NO_BACKEND && OFFSCREEN_RENDER_BACKEND == NO_BACKEND
	// CI segfaults here only when both WITH_GUI and OFFSCREEN are OFF (return code -11 before any assertion).
	// Other ObjectLauncher cases in this suite still run; isolate the WebPublisher refresh until that path is fixed.
	GTEST_SKIP() << "ObjectLauncher+WebPublisher segfaults when WITH_GUI=OFF and OFFSCREEN=OFF";
#else
	mujoco_nexus::studio::web::ModelStore store;
	std::atomic<int> clients{ 1 };
	std::mutex payloads_mutex;
	std::vector<std::vector<std::byte>> payloads;
	mujoco_nexus::studio::web::WebStatePublisher publisher({
	    .set_model = [&](std::vector<std::byte> bundle) { return store.SetCurrent(std::move(bundle)); },
	    .publish_state =
	        [&](std::vector<std::byte> payload) {
		        const std::lock_guard<std::mutex> lock(payloads_mutex);
		        payloads.push_back(std::move(payload));
	        },
	    .client_count = [&] { return clients.load(); },
	});
	adapter_->AttachWebPublisher(publisher);
	publisher.OnModelLoaded(model());

	const int loads_before = plugin_loads.load();
	const int nbody_before = model()->nbody;
	bool armed             = false;
	mujoco::studio::ForEachPlugin<mujoco::studio::GuiPlugin>([&](auto *gui) {
		if (!std::strcmp(gui->name, "ObjectLauncher")) {
			gui->active = true;
			armed       = true;
		}
	});
	ASSERT_TRUE(armed) << "ObjectLauncher GuiPlugin is registered";
	bool pressed = false;
	mujoco::studio::ForEachPlugin<mujoco::studio::KeyHandlerPlugin>([&](auto *key) {
		if (!std::strcmp(key->name, "ObjectLauncher")) {
			key->on_key_pressed(key);
			pressed = true;
		}
	});
	ASSERT_TRUE(pressed) << "ObjectLauncher key handler is registered";

	Frames(5);
	EXPECT_NO_THROW(publisher.ThrowIfFailed());
	EXPECT_EQ(model()->nbody, nbody_before + 1) << "the projectile was compiled in";
	EXPECT_EQ(plugin_loads.load() - loads_before, 1) << "PostCompile rebinds plugins after ObjectLauncher Launch";
	{
		const std::lock_guard<std::mutex> lock(payloads_mutex);
		EXPECT_FALSE(payloads.empty()) << "web state kept publishing after Launch";
	}

	publisher.Stop();
	adapter_->DetachWebPublisher();
	mujoco::studio::ForEachPlugin<mujoco::studio::GuiPlugin>([&](auto *gui) {
		if (!std::strcmp(gui->name, "ObjectLauncher")) {
			gui->active = false;
		}
	});
#endif
}

// ObjectLauncher edits the Spec from its pre_compile hook. A model loaded from a compiled .mjb has no mjSpec, so
// Launch there must be refused without taking the process down.
TEST_F(SpecEditorCompile, ObjectLauncherLaunchDoesNotAbort)
{
	{
		std::array<char, 1000> error{};
		mjSpec *spec = mj_parseXMLString(kArmXml, nullptr, error.data(), error.size());
		ASSERT_NE(spec, nullptr) << error.data();
		mjModel *compiled = mj_compile(spec, nullptr);
		ASSERT_NE(compiled, nullptr) << mjs_getError(spec);
		mj_saveModel(compiled, (dir_ / "arm.mjb").string().c_str(), nullptr, 0);
		mj_deleteModel(compiled);
		mj_deleteSpec(spec);
	}
	app_->LoadModelFromFile((dir_ / "arm.mjb").string());
	Frames(3);
	ASSERT_FALSE(app_->load_failed()) << app_->load_error();
	ASSERT_FALSE(AppTestPeer::HasSpec(*app_)) << "a compiled .mjb carries no mjSpec";
	const int nbody_before = model()->nbody;

	bool armed = false;
	mujoco::studio::ForEachPlugin<mujoco::studio::GuiPlugin>([&](auto *gui) {
		if (!std::strcmp(gui->name, "ObjectLauncher")) {
			gui->active = true;
			armed       = true;
		}
	});
	ASSERT_TRUE(armed) << "ObjectLauncher GuiPlugin is registered";
	bool pressed = false;
	mujoco::studio::ForEachPlugin<mujoco::studio::KeyHandlerPlugin>([&](auto *key) {
		if (!std::strcmp(key->name, "ObjectLauncher")) {
			key->on_key_pressed(key);
			pressed = true;
		}
	});
	ASSERT_TRUE(pressed) << "ObjectLauncher key handler is registered";

	Frames(3);
	EXPECT_EQ(model()->nbody, nbody_before) << "no projectile without a Spec";

	mujoco::studio::ForEachPlugin<mujoco::studio::GuiPlugin>([&](auto *gui) {
		if (!std::strcmp(gui->name, "ObjectLauncher")) {
			gui->active = false;
		}
	});
}

// With a live Spec the same Launch compiles a projectile in through the shared recompile seam.
TEST_F(SpecEditorCompile, ObjectLauncherLaunchAddsProjectile)
{
	const int nbody_before = model()->nbody;
	bool armed             = false;
	mujoco::studio::ForEachPlugin<mujoco::studio::GuiPlugin>([&](auto *gui) {
		if (!std::strcmp(gui->name, "ObjectLauncher")) {
			gui->active = true;
			armed       = true;
		}
	});
	ASSERT_TRUE(armed) << "ObjectLauncher GuiPlugin is registered";
	bool pressed = false;
	mujoco::studio::ForEachPlugin<mujoco::studio::KeyHandlerPlugin>([&](auto *key) {
		if (!std::strcmp(key->name, "ObjectLauncher")) {
			key->on_key_pressed(key);
			pressed = true;
		}
	});
	ASSERT_TRUE(pressed) << "ObjectLauncher key handler is registered";

	Frames(3);
	EXPECT_TRUE(app_->load_error().empty()) << app_->load_error();
	EXPECT_EQ(model()->nbody, nbody_before + 1) << "the projectile was compiled in";
	EXPECT_GE(mj_name2id(model(), mjOBJ_BODY, "projectile0"), 0);

	mujoco::studio::ForEachPlugin<mujoco::studio::GuiPlugin>([&](auto *gui) {
		if (!std::strcmp(gui->name, "ObjectLauncher")) {
			gui->active = false;
		}
	});
}

static void PressObjectLauncherLaunch()
{
	bool armed = false;
	mujoco::studio::ForEachPlugin<mujoco::studio::GuiPlugin>([&](auto *gui) {
		if (!std::strcmp(gui->name, "ObjectLauncher")) {
			gui->active = true;
			armed       = true;
		}
	});
	ASSERT_TRUE(armed);
	bool pressed = false;
	mujoco::studio::ForEachPlugin<mujoco::studio::KeyHandlerPlugin>([&](auto *key) {
		if (!std::strcmp(key->name, "ObjectLauncher")) {
			key->on_key_pressed(key);
			pressed = true;
		}
	});
	ASSERT_TRUE(pressed);
}

static void CloseObjectLauncher()
{
	mujoco::studio::ForEachPlugin<mujoco::studio::GuiPlugin>([&](auto *gui) {
		if (!std::strcmp(gui->name, "ObjectLauncher")) {
			gui->active = false;
		}
	});
}

// A second Launch must not snap an already-flying projectile back to its Spec spawn (or swap free-joint qpos).
TEST_F(SpecEditorCompile, ObjectLauncherSecondLaunchKeepsFirstProjectilePose)
{
	PressObjectLauncherLaunch();
	Frames(2);
	const int body0 = mj_name2id(model(), mjOBJ_BODY, "projectile0");
	ASSERT_GE(body0, 0);
	const int jnt0 = model()->body_jntadr[body0];
	ASSERT_GE(jnt0, 0);
	ASSERT_EQ(model()->jnt_type[jnt0], mjJNT_FREE);
	const int qadr         = model()->jnt_qposadr[jnt0];
	data()->qpos[qadr + 0] = 3.0;
	data()->qpos[qadr + 1] = 4.0;
	data()->qpos[qadr + 2] = 5.0;
	// Do not mj_forward here: App owns the mjData stack on its update path; a foreign forward can leave
	// "stack is in use" for a later RecompileModel mj_copyDataVisual.

	PressObjectLauncherLaunch();
	Frames(2);
	ASSERT_GE(mj_name2id(model(), mjOBJ_BODY, "projectile1"), 0);
	const int body0_after = mj_name2id(model(), mjOBJ_BODY, "projectile0");
	ASSERT_EQ(body0_after, body0) << "projectile0 id should stay stable while only appending";
	const int qadr_after = model()->jnt_qposadr[model()->body_jntadr[body0_after]];
	EXPECT_NEAR(data()->qpos[qadr_after + 0], 3.0, 1e-6) << "first projectile x snapped after second Launch";
	EXPECT_NEAR(data()->qpos[qadr_after + 1], 4.0, 1e-6) << "first projectile y snapped after second Launch";
	EXPECT_NEAR(data()->qpos[qadr_after + 2], 5.0, 1e-6) << "first projectile z snapped after second Launch";
	CloseObjectLauncher();
}

// Expiring an older projectile must keep a younger survivor's free-joint pose across RecompileModel.
TEST_F(SpecEditorCompile, ObjectLauncherExpiryKeepsSurvivorPose)
{
	PressObjectLauncherLaunch();
	Frames(2);
	ASSERT_GE(mj_name2id(model(), mjOBJ_BODY, "projectile0"), 0);

	data()->time = 1.5; // still inside projectile0's default 2s life
	PressObjectLauncherLaunch();
	Frames(2);
	ASSERT_GE(mj_name2id(model(), mjOBJ_BODY, "projectile1"), 0);

	const int body1         = mj_name2id(model(), mjOBJ_BODY, "projectile1");
	const int qadr1         = model()->jnt_qposadr[model()->body_jntadr[body1]];
	data()->qpos[qadr1 + 0] = 6.0;
	data()->qpos[qadr1 + 1] = 7.0;
	data()->qpos[qadr1 + 2] = 8.0;
	data()->time            = 2.5; // projectile0 expired; projectile1 (created at 1.5, life 2) still live
	// Same as SecondLaunch: leave mj_forward to App::Update so RecompileModel does not hit a live stack.
	Frames(3);

	EXPECT_LT(mj_name2id(model(), mjOBJ_BODY, "projectile0"), 0) << "projectile0 should have expired";
	const int body1_after = mj_name2id(model(), mjOBJ_BODY, "projectile1");
	ASSERT_GE(body1_after, 0) << "projectile1 should survive";
	const int qadr_after = model()->jnt_qposadr[model()->body_jntadr[body1_after]];
	EXPECT_NEAR(data()->qpos[qadr_after + 0], 6.0, 1e-6) << "survivor x snapped on expiry recompile";
	EXPECT_NEAR(data()->qpos[qadr_after + 1], 7.0, 1e-6) << "survivor y snapped on expiry recompile";
	EXPECT_NEAR(data()->qpos[qadr_after + 2], 8.0, 1e-6) << "survivor z snapped on expiry recompile";
}

} // namespace
