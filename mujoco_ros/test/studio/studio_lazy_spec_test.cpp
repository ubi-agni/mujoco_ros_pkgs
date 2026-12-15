// A description bundle loads into Studio as a composed .mjb, which has no mjSpec. SpecExplorer and SpecEditor need one
// shared spec, so the host rebuilds it from the compose inputs on first use, provided those still hash as they did at
// load, and attaches it without replacing the live model. The session's spec belongs to the model the host installed:
// any other model load drops the claim to it.

#include <gtest/gtest.h>

#include <mujoco/mujoco.h>
#include <mujoco_nexus/description_converter.hpp>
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
#include <studio/sim/model_holder.h>
#include <studio/sim/step_control.h>
#include <studio/ux/plugin.h>
#include <studio/ux/viewer_role.h>

#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <future>
#include <iterator>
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
	static mjSpec *Spec(App &app) { return app.spec(); }
	static mjSpec *EditorSpec(App &app) { return app.spec_editor_.GetActiveSpec(); }
	static std::uint64_t ModelChange(App &app) { return app.model_change_; }
	static bool EnsureLiveSpec(App &app) { return app.EnsureLiveSpec(); }
	static void Update(App &app, int frames)
	{
		for (int i = 0; i < frames; ++i) {
			app.Update();
			app.BuildGui();
			app.Render();
		}
	}
};

} // namespace mujoco::studio

namespace {

namespace fs = std::filesystem;
using mujoco::studio::App;
using mujoco::studio::AppTestPeer;
using mujoco::studio::ViewerRoleStatus;

constexpr char kWorldPrefix[] = R"(<mujoco model="lazy_spec_test">
  <worldbody>
    <frame name="spawn_frame" pos="0 0 0"/>
    <geom name="floor" type="plane" size="2 2 0.1"/>)";

constexpr char kWorldSuffix[] = R"(
  </worldbody>
</mujoco>)";

std::string World(const std::string &extra = "")
{
	return std::string(kWorldPrefix) + extra + kWorldSuffix;
}

const std::string kCrate = R"(<geom name="crate" type="box" size="0.1 0.1 0.1" pos="1 0 0.1"/>)";

constexpr char kOneBodyXml[] = R"(<mujoco><worldbody>
  <body name="a"><joint name="j" type="hinge"/><geom type="sphere" size="0.1"/></body>
</worldbody></mujoco>)";

mjSpec *ParseOneBody()
{
	char error[1000] = { 0 };
	mjSpec *spec     = mj_parseXMLString(kOneBodyXml, nullptr, error, sizeof(error));
	EXPECT_NE(spec, nullptr) << error;
	return spec;
}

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

std::string UniqueDir(const char *stem)
{
	static int counter = 0;
	return (fs::temp_directory_path() / (std::string(stem) + std::to_string(getpid()) + "_" + std::to_string(counter++)))
	    .string();
}

TEST(ComposeRobotCacheIntoWorldSpec, ReturnsEditableSpecThatCompilesWithoutMeshVfs)
{
	const fs::path dir = UniqueDir("lazy_spec_compose_");
	fs::create_directories(dir);
	fs::copy(fs::path(TEST_RESOURCES_DIR) / "mesh_robot", dir / "robot", fs::copy_options::recursive);
	const std::string world = (dir / "world.xml").string();
	std::ofstream(world) << World(kCrate);

	mujoco_nexus::RobotCacheRef ref;
	const std::string mjb =
	    mujoco_nexus::SaveDescriptionToTempMjb((dir / "robot" / "mesh_robot.urdf").string(), "", nullptr, {}, false, "",
	                                           mujoco_nexus::BaseMode::kFixed, nullptr, &ref);
	std::remove(mjb.c_str());
	ASSERT_FALSE(ref.path.empty());

	mjSpec *spec = mujoco_nexus::ComposeRobotCacheIntoWorldSpec(ref.path, world, ref.compose_options);
	ASSERT_NE(spec, nullptr);
	EXPECT_NE(mjs_findElement(spec, mjOBJ_GEOM, "crate"), nullptr) << "the world is part of the composed spec";
	mjsElement *body = mjs_firstElement(spec, mjOBJ_BODY);
	EXPECT_NE(body, nullptr);

	// The robot cache's mesh directories are not known to whoever compiles this spec later.
	mjModel *model = mj_compile(spec, nullptr);
	ASSERT_NE(model, nullptr) << mjs_getError(spec);
	EXPECT_GE(model->nmesh, 1);
	EXPECT_NE(mj_name2id(model, mjOBJ_BODY, "base_link"), -1);
	mj_deleteModel(model);
	mj_deleteSpec(spec);
	fs::remove_all(dir);
}

TEST(ModelHolderAttachSpec, DoesNotReplaceModel)
{
	mjSpec *source = ParseOneBody();
	ASSERT_NE(source, nullptr);
	mjModel *compiled = mj_compile(source, nullptr);
	ASSERT_NE(compiled, nullptr);
	const std::string mjb = UniqueDir("lazy_spec_holder_") + ".mjb";
	mj_saveModel(compiled, mjb.c_str(), nullptr, 0);
	mj_deleteModel(compiled);
	mj_deleteSpec(source);

	auto holder = mujoco::studio::ModelHolder::FromFile(mjb);
	std::remove(mjb.c_str());
	ASSERT_TRUE(holder->ok()) << holder->error();
	ASSERT_EQ(holder->spec(), nullptr) << "a compiled model carries no spec";
	mjModel *const model = holder->model();
	mjData *const data   = holder->data();

	mjSpec *attached = ParseOneBody();
	holder->AttachSpec(attached);

	EXPECT_EQ(holder->spec(), attached);
	EXPECT_EQ(holder->model(), model);
	EXPECT_EQ(holder->data(), data);
	EXPECT_TRUE(holder->ok());
}

TEST(ModelHolderAttachSpec, RejectsNullAndASecondSpec)
{
	mjSpec *owned = ParseOneBody();
	auto holder   = mujoco::studio::ModelHolder::FromSpec(owned);
	ASSERT_TRUE(holder->ok()) << holder->error();

	mjSpec *extra = ParseOneBody();
	EXPECT_THROW(holder->AttachSpec(extra), std::logic_error) << "the holder already has a spec";
	EXPECT_EQ(holder->spec(), owned);
	mj_deleteSpec(extra);
	EXPECT_THROW(holder->AttachSpec(nullptr), std::invalid_argument);
}

TEST(ModelHolderAttachSpec, RejectsAHolderWithoutAValidModel)
{
	auto holder = mujoco::studio::ModelHolder::FromFile("/nonexistent/lazy_spec_missing.xml");
	ASSERT_FALSE(holder->ok());

	mjSpec *spec = ParseOneBody();
	EXPECT_THROW(holder->AttachSpec(spec), std::logic_error);
	EXPECT_EQ(holder->spec(), nullptr) << "a refused attach takes no ownership";
	mj_deleteSpec(spec);
}

// A robot cache entry for the hash tests; the cache is keyed on robot content, so repeated runs share it.
struct CachedRobotFixture
{
	CachedRobotFixture()
	{
		dir = UniqueDir("lazy_spec_hash_");
		fs::create_directories(dir);
		std::ofstream(fs::path(dir) / "robot.urdf")
		    << std::ifstream(std::string(TEST_RESOURCES_DIR) + "/two_link_robot.urdf").rdbuf();
		world = (fs::path(dir) / "world.xml").string();
		std::ofstream(world) << World();
		const std::string mjb =
		    mujoco_nexus::SaveDescriptionToTempMjb((fs::path(dir) / "robot.urdf").string(), "", nullptr, {}, false, "",
		                                           mujoco_nexus::BaseMode::kFixed, nullptr, &ref);
		std::remove(mjb.c_str());
	}
	~CachedRobotFixture() { fs::remove_all(dir); }
	std::string Hash(const std::string &robot, const std::string &world_file,
	                 const mujoco_nexus::ComposeOptions &options)
	{
		return mujoco_nexus::HashComposeInputs(robot, world_file, options);
	}
	std::string dir;
	std::string world;
	mujoco_nexus::RobotCacheRef ref;
};

TEST(LazySpecHash, SameInputsHashEqualAndEachInputChangesIt)
{
	CachedRobotFixture f;
	ASSERT_FALSE(f.ref.path.empty());
	const std::string base = f.Hash(f.ref.path, f.world, f.ref.compose_options);
	EXPECT_EQ(f.Hash(f.ref.path, f.world, f.ref.compose_options), base);

	std::ofstream(f.world, std::ios::trunc) << World(kCrate);
	EXPECT_NE(f.Hash(f.ref.path, f.world, f.ref.compose_options), base) << "world bytes";
	std::ofstream(f.world, std::ios::trunc) << World();
	ASSERT_EQ(f.Hash(f.ref.path, f.world, f.ref.compose_options), base);

	const std::string edited_cache = (fs::path(f.dir) / "robot_edited.xml").string();
	{
		std::ifstream in(f.ref.path);
		std::ofstream(edited_cache) << in.rdbuf() << "<!-- edited -->";
	}
	EXPECT_NE(f.Hash(edited_cache, f.world, f.ref.compose_options), base) << "robot cache bytes";

	mujoco_nexus::ComposeOptions other = f.ref.compose_options;
	other.prefix += "other_";
	EXPECT_NE(f.Hash(f.ref.path, f.world, other), base) << "prefix";
	other           = f.ref.compose_options;
	other.base_mode = other.base_mode == mujoco_nexus::BaseMode::kFixed ? mujoco_nexus::BaseMode::kFree :
	                                                                      mujoco_nexus::BaseMode::kFixed;
	EXPECT_NE(f.Hash(f.ref.path, f.world, other), base) << "base mode";
	const mjtNum pos[3] = { 0.1, 0.2, 0.3 };
	other               = f.ref.compose_options;
	other.pos           = pos;
	EXPECT_NE(f.Hash(f.ref.path, f.world, other), base) << "pose";
}

TEST(LazySpecHash, MissingInputThrows)
{
	CachedRobotFixture f;
	EXPECT_THROW(f.Hash(f.ref.path, (fs::path(f.dir) / "missing.xml").string(), f.ref.compose_options),
	             std::runtime_error);
	EXPECT_THROW(f.Hash((fs::path(f.dir) / "missing_robot.xml").string(), f.world, f.ref.compose_options),
	             std::runtime_error);
}

// The host side of the callback, driven with hand-made sessions.
mujoco_nexus::studio::WorldReloadSession HandMadeSession(std::string stored, std::string current, int *compose_calls,
                                                         bool compose_throws)
{
	mujoco_nexus::studio::WorldReloadSession session;
	session.composed_inputs_hash = std::move(stored);
	session.hash_compose_inputs  = [current] { return current; };
	session.compose_spec         = [compose_calls, compose_throws]() -> mjSpec         *{
      ++*compose_calls;
      if (compose_throws) {
         throw std::runtime_error("compose exploded");
      }
      return ParseOneBody();
	};
	return session;
}

TEST(LazySpecBackend, WithoutASessionThereIsNoSpecAndNothingToReport)
{
	mujoco_nexus::studio::StudioControlBackend backend(/*eval_mode=*/false);
	std::string error;
	EXPECT_EQ(backend.ComposeLiveSpec(error), nullptr);
	EXPECT_TRUE(error.empty()) << "a model without a session is the quiet no-spec state: " << error;
}

TEST(LazySpecBackend, MatchingHashComposesTheSpec)
{
	mujoco_nexus::studio::StudioControlBackend backend(/*eval_mode=*/false);
	int calls = 0;
	backend.SetWorldReloadSession(HandMadeSession("h", "h", &calls, false));
	std::string error;
	mjSpec *spec = backend.ComposeLiveSpec(error);
	EXPECT_NE(spec, nullptr) << error;
	EXPECT_EQ(calls, 1);
	if (spec != nullptr) {
		mj_deleteSpec(spec);
	}
}

TEST(LazySpecBackend, ChangedHashReportsAndDoesNotCompose)
{
	mujoco_nexus::studio::StudioControlBackend backend(/*eval_mode=*/false);
	int calls = 0;
	backend.SetWorldReloadSession(HandMadeSession("at_load", "changed", &calls, false));
	std::string error;
	EXPECT_EQ(backend.ComposeLiveSpec(error), nullptr);
	EXPECT_FALSE(error.empty());
	EXPECT_EQ(calls, 0) << "a mismatch is decided before any rebuild";
}

TEST(LazySpecBackend, ComposeFailureIsReportedWithItsReason)
{
	mujoco_nexus::studio::StudioControlBackend backend(/*eval_mode=*/false);
	int calls = 0;
	backend.SetWorldReloadSession(HandMadeSession("h", "h", &calls, true));
	std::string error;
	EXPECT_EQ(backend.ComposeLiveSpec(error), nullptr);
	EXPECT_NE(error.find("compose exploded"), std::string::npos) << error;
}

class LazySpec : public ::testing::Test
{
protected:
	void SetUp() override
	{
		ASSERT_EQ(setenv("HOME", TEST_STUDIO_HOME, 1), 0);
		dir_ = UniqueDir("studio_lazy_spec_");
		fs::create_directories(dir_);
		std::ofstream(dir_ / "robot.urdf") << std::ifstream(std::string(TEST_RESOURCES_DIR) + "/two_link_robot.urdf")
		                                          .rdbuf();
		world_path_ = (dir_ / "world.xml").string();
		WriteWorld(World());

		bundle_.urdf.kind = mujoco_nexus::DescriptionSource::Kind::kFile;
		bundle_.urdf.path = (dir_ / "robot.urdf").string();
		bundle_.base_mode = mujoco_nexus::BaseMode::kFixed;
		const auto load   = mujoco_nexus::studio::ResolveInitialLoad(world_path_, bundle_);
		// Studio may load it again (stock reload), so it lives until the test ends.
		other_mjbs_.push_back(load.temp_file);
		ASSERT_TRUE(load.world_reload.has_value());
		backend_.SetWorldReloadSession(*load.world_reload);

		core_.AttachPorts(no_config_, clock_);
		core_.AttachPluginFactory(factory_);
		adapter_ = std::make_unique<mujoco_nexus::studio::StudioAdapter>(core_, backend_, offscreen_, false);

		mujoco::studio::RegisterProviders();
		App::Config config;
		config.width            = 640;
		config.height           = 480;
		config.ini_path         = (dir_ / "studio.ini").string();
		config.gfx_mode         = mujoco::studio::GraphicsMode::FilamentVulkanSoftware;
		config.hide_window      = true;
		config.may_mutate       = [] { return true; };
		config.viewer_role      = [] { return ViewerRoleStatus{ .active = true, .slot_vacant = false }; };
		config.ensure_live_spec = [this](std::string &error) {
			++host_spec_requests_;
			return backend_.ComposeLiveSpec(error);
		};
		app_ = std::make_unique<App>(std::move(config));
		backend_.AttachSimControl(app_->sim_control());
		// Painting a spec panel is what seeds the spec; each test opens the one it exercises.
		app_->native_ui_context().inspector_panel = false;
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
		for (const auto &path : other_mjbs_) {
			std::remove(path.c_str());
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

	bool Reload()
	{
		auto accepted = std::async(std::launch::async, [this] { return core_.RequestReloadWorld(); });
		while (accepted.wait_for(std::chrono::milliseconds(1)) != std::future_status::ready) {
			Frames(1);
		}
		return accepted.get();
	}

	mjModel *model() { return AppTestPeer::Model(*app_); }

	// A second composed model of the same robot (same joint and actuator counts) from another world file.
	std::string OtherWorldMjb()
	{
		const std::string other_world = (dir_ / "other_world.xml").string();
		std::ofstream(other_world) << World(kCrate);
		const auto other = mujoco_nexus::studio::ResolveInitialLoad(other_world, bundle_);
		other_mjbs_.push_back(other.temp_file);
		return other.temp_file;
	}

	fs::path dir_;
	std::string world_path_;
	mujoco_nexus::DescriptionBundle bundle_;
	std::vector<std::string> other_mjbs_;
	NoConfig no_config_;
	NullClock clock_;
	NoPlugins factory_;
	int host_spec_requests_ = 0;
	mujoco_nexus::studio::StudioControlBackend backend_{ /*eval_mode=*/false };
	mujoco_nexus::middleware::MiddlewareCore core_{ backend_ };
	mujoco_nexus::rendering::OffscreenHost offscreen_{ mujoco_nexus::rendering::CreateDisabledRenderBackend() };
	std::unique_ptr<mujoco_nexus::studio::StudioAdapter> adapter_;
	std::unique_ptr<App> app_;
};

TEST_F(LazySpec, EnsureLiveSpecAttachesOnce)
{
	ASSERT_EQ(AppTestPeer::Spec(*app_), nullptr) << "the description-bundle load has no spec";
	mjModel *const model_before = model();

	ASSERT_TRUE(AppTestPeer::EnsureLiveSpec(*app_)) << app_->load_error();
	mjSpec *const attached = AppTestPeer::Spec(*app_);
	ASSERT_NE(attached, nullptr);
	EXPECT_NE(mjs_findElement(attached, mjOBJ_BODY, "link_1"), nullptr);
	EXPECT_NE(AppTestPeer::EditorSpec(*app_), nullptr) << "SpecEditor is seeded from the attached spec";
	EXPECT_EQ(model(), model_before) << "attaching a spec does not replace the live model";
	EXPECT_EQ(host_spec_requests_, 1);

	ASSERT_TRUE(AppTestPeer::EnsureLiveSpec(*app_));
	EXPECT_EQ(AppTestPeer::Spec(*app_), attached) << "an attached spec is never re-seeded";
	EXPECT_EQ(host_spec_requests_, 1) << "no second rebuild while a spec is present";
}

TEST_F(LazySpec, SpecExplorerPaintAttachesTheSpec)
{
	Frames(2);
	EXPECT_EQ(AppTestPeer::Spec(*app_), nullptr) << "nothing needs a spec while both spec panels are closed";
	EXPECT_EQ(host_spec_requests_, 0);

	app_->native_ui_context().inspector_panel = true;
	Frames(2);
	EXPECT_NE(AppTestPeer::Spec(*app_), nullptr);
	EXPECT_EQ(host_spec_requests_, 1) << "repeated paints seed once";
}

TEST_F(LazySpec, SpecEditorPaintAttachesTheSameSpec)
{
	app_->native_ui_context().editor_panel = true;
	Frames(2);
	mjSpec *const attached = AppTestPeer::Spec(*app_);
	ASSERT_NE(attached, nullptr);
	EXPECT_NE(AppTestPeer::EditorSpec(*app_), nullptr);

	app_->native_ui_context().inspector_panel = true;
	Frames(2);
	EXPECT_EQ(AppTestPeer::Spec(*app_), attached) << "SpecExplorer and SpecEditor share one spec";
	EXPECT_EQ(host_spec_requests_, 1);
}

// Opens the ObjectLauncher window and fires its Enter binding, the way a Launch press arms the plugin.
void PressObjectLauncherLaunch()
{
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
}

void CloseObjectLauncher()
{
	mujoco::studio::ForEachPlugin<mujoco::studio::GuiPlugin>([&](auto *gui) {
		if (!std::strcmp(gui->name, "ObjectLauncher")) {
			gui->active = false;
		}
	});
}

// Launch on a description-bundle (.mjb) model attaches the spec by itself: no spec panel was ever opened.
TEST_F(LazySpec, ObjectLauncherLaunchAttachesSpecAndAddsProjectile)
{
	ASSERT_EQ(AppTestPeer::Spec(*app_), nullptr);
	ASSERT_EQ(host_spec_requests_, 0);
	const int nbody_before = model()->nbody;

	PressObjectLauncherLaunch();
	Frames(3);
	CloseObjectLauncher();

	EXPECT_EQ(host_spec_requests_, 1) << "Launch asked the host for the spec";
	EXPECT_NE(AppTestPeer::Spec(*app_), nullptr);
	EXPECT_TRUE(app_->load_error().empty()) << app_->load_error();
	EXPECT_EQ(model()->nbody, nbody_before + 1) << "the projectile was compiled in";
	EXPECT_GE(mj_name2id(model(), mjOBJ_BODY, "projectile0"), 0);
}

// When the host cannot rebuild the spec, Launch is refused loudly and the process survives.
TEST_F(LazySpec, ObjectLauncherLaunchRefusedWhenSpecUnavailable)
{
	WriteWorld(World(kCrate)); // the compose inputs no longer match the live model
	const int nbody_before = model()->nbody;

	PressObjectLauncherLaunch();
	Frames(3);
	CloseObjectLauncher();

	EXPECT_EQ(AppTestPeer::Spec(*app_), nullptr);
	EXPECT_FALSE(app_->load_error().empty()) << "the failed attach is shown";
	EXPECT_EQ(model()->nbody, nbody_before) << "no projectile without a spec";
}

TEST_F(LazySpec, EnsureLiveSpecHashMismatchFailsLoud)
{
	// The world changed after the model was composed: the rebuilt spec would not describe the live model.
	WriteWorld(World(kCrate));

	EXPECT_FALSE(AppTestPeer::EnsureLiveSpec(*app_));
	EXPECT_EQ(AppTestPeer::Spec(*app_), nullptr) << "no spec is attached on a mismatch";
	EXPECT_EQ(AppTestPeer::EditorSpec(*app_), nullptr);
	EXPECT_FALSE(app_->load_error().empty()) << "the failure is shown, not swallowed";
	EXPECT_EQ(host_spec_requests_, 1);

	EXPECT_FALSE(AppTestPeer::EnsureLiveSpec(*app_));
	EXPECT_EQ(host_spec_requests_, 1) << "a failure is not retried every frame";
}

TEST_F(LazySpec, EnsureLiveSpecAfterReloadClearsAndReseeds)
{
	ASSERT_TRUE(AppTestPeer::EnsureLiveSpec(*app_));
	ASSERT_NE(AppTestPeer::Spec(*app_), nullptr);
	ASSERT_EQ(mjs_findElement(AppTestPeer::Spec(*app_), mjOBJ_GEOM, "crate"), nullptr);

	WriteWorld(World(kCrate));
	ASSERT_TRUE(Reload());
	Frames(3);
	ASSERT_GE(mj_name2id(model(), mjOBJ_GEOM, "crate"), 0) << "the reloaded world is live";
	EXPECT_EQ(AppTestPeer::Spec(*app_), nullptr) << "Reload world drops the spec of the previous model";

	ASSERT_TRUE(AppTestPeer::EnsureLiveSpec(*app_)) << app_->load_error();
	ASSERT_NE(AppTestPeer::Spec(*app_), nullptr);
	EXPECT_NE(mjs_findElement(AppTestPeer::Spec(*app_), mjOBJ_GEOM, "crate"), nullptr)
	    << "the new spec is composed from the reloaded world under its new digest";
}

TEST_F(LazySpec, HandLoadedModelAfterTheSessionLoadGetsNoSpec)
{
	const std::string other = OtherWorldMjb();
	app_->LoadModelFromFile(other);
	ASSERT_FALSE(app_->load_failed()) << app_->load_error();
	Frames(3);
	ASSERT_GE(mj_name2id(model(), mjOBJ_GEOM, "crate"), 0) << "the hand-loaded model is live";

	EXPECT_FALSE(AppTestPeer::EnsureLiveSpec(*app_));
	EXPECT_EQ(AppTestPeer::Spec(*app_), nullptr) << "the session's spec describes another model";
	EXPECT_EQ(AppTestPeer::EditorSpec(*app_), nullptr);
	EXPECT_EQ(host_spec_requests_, 0) << "the host is not asked about a model it did not install";
	EXPECT_TRUE(app_->load_error().empty()) << "this is the quiet no-spec state: " << app_->load_error();
}

TEST_F(LazySpec, StockReloadOfTheSessionModelAlsoDropsTheClaim)
{
	ASSERT_TRUE(AppTestPeer::EnsureLiveSpec(*app_));
	ASSERT_TRUE(app_->RequestModelReload(app_->native_ui_context()));
	Frames(3);
	EXPECT_EQ(AppTestPeer::Spec(*app_), nullptr) << "a full reload clears the spec";
	EXPECT_FALSE(AppTestPeer::EnsureLiveSpec(*app_));
	EXPECT_EQ(host_spec_requests_, 1) << "and the session is not consulted again";
}

TEST_F(LazySpec, ReloadWorldRestoresTheClaimAfterAHandLoad)
{
	app_->LoadModelFromFile(OtherWorldMjb());
	ASSERT_FALSE(app_->load_failed()) << app_->load_error();
	Frames(2);
	ASSERT_FALSE(AppTestPeer::EnsureLiveSpec(*app_));

	WriteWorld(World(kCrate));
	ASSERT_TRUE(Reload()) << app_->load_error();
	Frames(3);
	ASSERT_TRUE(AppTestPeer::EnsureLiveSpec(*app_)) << "the swapped-in model is the session's again";
	EXPECT_NE(mjs_findElement(AppTestPeer::Spec(*app_), mjOBJ_GEOM, "crate"), nullptr);
}

TEST_F(LazySpec, RefusedReloadWorldKeepsTheDigestOfTheLiveModel)
{
	// A free body adds DOFs, so the swap is refused and the live model keeps the original world.
	WriteWorld(
	    World(kCrate + R"(<body name="block" pos="1 0 1"><freejoint/><geom type="box" size="0.1 0.1 0.1"/></body>)"));
	ASSERT_FALSE(Reload());
	Frames(2);

	WriteWorld(World());
	EXPECT_TRUE(AppTestPeer::EnsureLiveSpec(*app_))
	    << "the original world still matches the live model's digest: " << app_->load_error();
}

// A plain model of any origin gets no spec and no error. Studio registers the mujoco_ros plugins once per process
// and aborts without an adapter, so this runs under the fixture's adapter, in place of its App.
TEST_F(LazySpec, ModelWithoutAHostSpecStaysQuiet)
{
	app_.reset();
	const fs::path dir = UniqueDir("studio_lazy_spec_plain_");
	fs::create_directories(dir);
	mjSpec *source = ParseOneBody();
	mjModel *model = mj_compile(source, nullptr);
	ASSERT_NE(model, nullptr);
	const std::string mjb = (dir / "plain.mjb").string();
	mj_saveModel(model, mjb.c_str(), nullptr, 0);
	mj_deleteModel(model);
	mj_deleteSpec(source);

	for (const bool with_callback : { false, true }) {
		App::Config config;
		config.width       = 320;
		config.height      = 240;
		config.ini_path    = (dir / "studio.ini").string();
		config.gfx_mode    = mujoco::studio::GraphicsMode::FilamentVulkanSoftware;
		config.hide_window = true;
		config.may_mutate  = [] { return true; };
		config.viewer_role = [] { return ViewerRoleStatus{ .active = true, .slot_vacant = false }; };
		if (with_callback) {
			// A host that has no spec to give answers with no spec and no reason.
			config.ensure_live_spec = [](std::string &) -> mjSpec * { return nullptr; };
		}
		App app(std::move(config));
		backend_.AttachSimControl(app.sim_control());
		app.LoadModelFromFile(mjb);
		ASSERT_FALSE(app.load_failed()) << app.load_error();
		app.native_ui_context().inspector_panel = true;
		app.native_ui_context().editor_panel    = true;
		AppTestPeer::Update(app, 3);
		EXPECT_EQ(AppTestPeer::Spec(app), nullptr);
		EXPECT_TRUE(app.load_error().empty()) << "with_callback=" << with_callback << ": " << app.load_error();
	}
	fs::remove_all(dir);
}

} // namespace
