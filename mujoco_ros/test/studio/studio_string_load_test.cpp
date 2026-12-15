// Loading a full model from an MJCF string or a file path through the Control API of a real Studio App with the
// mujoco_ros adapter attached. The operational status is 1 from the request until the new model is bound, and 0
// again afterwards, whether the load worked or not. A model that cannot load must leave the running one untouched.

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
#include <studio/sim/step_control.h>
#include <studio/ux/viewer_role.h>

#include <unistd.h>

#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <future>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace mujoco::studio {

struct AppTestPeer
{
	static void Pause(App &app) { app.step_control_.SetPauseState(StepControl::PauseState::kNormalPaused); }
	static void Unpause(App &app) { app.step_control_.SetPauseState(StepControl::PauseState::kUnpaused); }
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

constexpr char kStartModel[] = R"(<mujoco model="start">
  <worldbody>
    <geom name="floor" type="plane" size="2 2 0.1"/>
    <body name="ball" pos="0 0 1">
      <joint name="ball_slide" type="slide" axis="1 0 0"/>
      <geom type="sphere" size="0.05"/>
    </body>
  </worldbody>
</mujoco>)";

constexpr char kLoadedModel[] = R"(<mujoco model="loaded">
  <worldbody>
    <geom name="floor" type="plane" size="2 2 0.1"/>
    <body name="cart" pos="0 0 1">
      <joint name="cart_hinge" type="hinge" axis="0 1 0"/>
      <geom type="capsule" size="0.05 0.2"/>
    </body>
  </worldbody>
</mujoco>)";

// Parses as XML but names a geom type MuJoCo does not know.
constexpr char kBrokenModel[] = R"(<mujoco><worldbody><geom type="no_such_type" size="1"/></worldbody></mujoco>)";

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

struct NoPlugins final : mujoco_nexus::IPluginAdapterFactory
{
	std::vector<std::unique_ptr<mujoco_nexus::IPluginAdapter>> CreateAdapters() override { return {}; }
};

class StudioStringLoad : public ::testing::Test
{
protected:
	void SetUp() override
	{
		ASSERT_EQ(setenv("HOME", TEST_STUDIO_HOME, 1), 0);
		static int counter = 0;
		dir_               = fs::temp_directory_path() /
		       ("studio_string_load_" + std::to_string(getpid()) + "_" + std::to_string(counter++));
		fs::create_directories(dir_);
		start_path_ = (dir_ / "start.xml").string();
		WriteFile(start_path_, kStartModel);

		core_.AttachPorts(no_config_, clock_);
		core_.AttachPluginFactory(plugins_);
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
		app_->LoadModelFromFile(start_path_);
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

	// The load runs on the App's thread, which is the test thread, so a request only completes while frames run.
	bool PumpUntilReady()
	{
		for (int i = 0; i < 200 && backend_.ControlOperationalStatus() != 0; ++i) {
			Frames(1);
		}
		Frames(2);
		return backend_.ControlOperationalStatus() == 0;
	}

	static void WriteFile(const std::string &path, const std::string &content)
	{
		std::ofstream(path, std::ios::trunc) << content;
	}

	std::string LoadError()
	{
		char error[1000] = "";
		backend_.ControlLoadResult(error, sizeof(error));
		return error;
	}

	mjModel *model() { return AppTestPeer::Model(*app_); }
	mjData *data() { return AppTestPeer::Data(*app_); }
	bool HasBody(const char *name) { return model() != nullptr && mj_name2id(model(), mjOBJ_BODY, name) >= 0; }

	// The prior model is intact: same object, same content, and it steps under Studio's own loop.
	void ExpectPriorModelStillSteps(mjModel *model_before, std::uint64_t change_before)
	{
		EXPECT_EQ(model(), model_before);
		EXPECT_EQ(AppTestPeer::ModelChange(*app_), change_before);
		ASSERT_TRUE(HasBody("ball"));
		EXPECT_FALSE(HasBody("cart"));
		const mjtNum time_before = data()->time;
		AppTestPeer::Unpause(*app_);
		Frames(5);
		EXPECT_GT(data()->time, time_before) << "the prior model keeps stepping";
	}

	fs::path dir_;
	std::string start_path_;
	NoConfig no_config_;
	NullClock clock_;
	NoPlugins plugins_;
	mujoco_nexus::studio::StudioControlBackend backend_{ /*eval_mode=*/false };
	mujoco_nexus::middleware::MiddlewareCore core_{ backend_ };
	mujoco_nexus::rendering::OffscreenHost offscreen_{ mujoco_nexus::rendering::CreateDisabledRenderBackend() };
	std::unique_ptr<mujoco_nexus::studio::StudioAdapter> adapter_;
	std::unique_ptr<App> app_;
};

TEST_F(StudioStringLoad, StringLoadQueuesAndReportsStatus)
{
	const std::uint64_t change_before = AppTestPeer::ModelChange(*app_);
	ASSERT_EQ(backend_.ControlOperationalStatus(), 0);

	backend_.ControlQueueModelStringLoad(kLoadedModel);
	EXPECT_EQ(backend_.ControlOperationalStatus(), 1) << "in flight until Studio installed the model";
	EXPECT_TRUE(HasBody("ball")) << "nothing changed before Studio ran the load";

	ASSERT_TRUE(PumpUntilReady());
	EXPECT_EQ(backend_.ControlOperationalStatus(), 0);
	EXPECT_TRUE(backend_.ControlLoadResult(nullptr, 0));
	EXPECT_EQ(LoadError(), "");
	EXPECT_GT(AppTestPeer::ModelChange(*app_), change_before);
	EXPECT_TRUE(HasBody("cart"));
	EXPECT_FALSE(HasBody("ball"));
}

TEST_F(StudioStringLoad, StringLoadThroughCoreReturnsTheLoadResult)
{
	char error[1000] = "stale";
	auto loaded =
	    std::async(std::launch::async, [&] { return core_.LoadModelFromString(kLoadedModel, error, sizeof(error)); });
	while (loaded.wait_for(std::chrono::milliseconds(1)) != std::future_status::ready) {
		Frames(1);
	}
	EXPECT_TRUE(loaded.get());
	Frames(2);
	EXPECT_TRUE(HasBody("cart"));
	EXPECT_STREQ(error, "");
}

TEST_F(StudioStringLoad, PathLoadSucceeds)
{
	const std::string path = (dir_ / "loaded.xml").string();
	WriteFile(path, kLoadedModel);

	backend_.ControlQueueModelStringLoad(path);
	EXPECT_EQ(backend_.ControlOperationalStatus(), 1);
	ASSERT_TRUE(PumpUntilReady());
	EXPECT_TRUE(backend_.ControlLoadResult(nullptr, 0));
	EXPECT_TRUE(HasBody("cart"));
	EXPECT_FALSE(HasBody("ball"));
}

TEST_F(StudioStringLoad, FailedStringLoadReturnsReadyAndKeepsPriorModel)
{
	mjModel *const model_before       = model();
	const std::uint64_t change_before = AppTestPeer::ModelChange(*app_);

	backend_.ControlQueueModelStringLoad(kBrokenModel);
	ASSERT_TRUE(PumpUntilReady());

	EXPECT_EQ(backend_.ControlOperationalStatus(), 0);
	char error[1000] = "";
	EXPECT_FALSE(backend_.ControlLoadResult(error, sizeof(error)));
	EXPECT_NE(std::string(error).find("no_such_type"), std::string::npos) << error;
	ExpectPriorModelStillSteps(model_before, change_before);
}

TEST_F(StudioStringLoad, FailedPathLoadReturnsReadyAndKeepsPriorModel)
{
	mjModel *const model_before       = model();
	const std::uint64_t change_before = AppTestPeer::ModelChange(*app_);

	backend_.ControlQueueModelStringLoad((dir_ / "missing_model.xml").string());
	ASSERT_TRUE(PumpUntilReady());

	EXPECT_EQ(backend_.ControlOperationalStatus(), 0);
	EXPECT_FALSE(backend_.ControlLoadResult(nullptr, 0));
	EXPECT_NE(LoadError().find("missing_model.xml"), std::string::npos) << LoadError();
	ExpectPriorModelStillSteps(model_before, change_before);
}

TEST_F(StudioStringLoad, FailedPathLoadOfBrokenFileKeepsPriorModel)
{
	const std::string path = (dir_ / "broken.xml").string();
	WriteFile(path, kBrokenModel);
	mjModel *const model_before       = model();
	const std::uint64_t change_before = AppTestPeer::ModelChange(*app_);

	backend_.ControlQueueModelStringLoad(path);
	ASSERT_TRUE(PumpUntilReady());

	EXPECT_FALSE(backend_.ControlLoadResult(nullptr, 0));
	ExpectPriorModelStillSteps(model_before, change_before);
}

// Both the check on the calling thread and Studio's load take .mjb through ModelHolder::FromFile, so a compiled model
// that loads here loaded in both.
TEST_F(StudioStringLoad, PathLoadOfCompiledMjbFileSucceeds)
{
	const std::string xml_path = (dir_ / "compiled.xml").string();
	const std::string mjb_path = (dir_ / "compiled.mjb").string();
	WriteFile(xml_path, kLoadedModel);
	char error[1000]  = "";
	mjModel *compiled = mj_loadXML(xml_path.c_str(), nullptr, error, sizeof(error));
	ASSERT_NE(compiled, nullptr) << error;
	mj_saveModel(compiled, mjb_path.c_str(), nullptr, 0);
	mj_deleteModel(compiled);
	ASSERT_TRUE(fs::is_regular_file(mjb_path));

	backend_.ControlQueueModelStringLoad(mjb_path);
	EXPECT_EQ(backend_.ControlOperationalStatus(), 1);
	ASSERT_TRUE(PumpUntilReady());

	EXPECT_TRUE(backend_.ControlLoadResult(nullptr, 0)) << LoadError();
	EXPECT_TRUE(HasBody("cart"));
	EXPECT_FALSE(HasBody("ball"));
}

// No model extension, so only the regular-file check tells a path from MJCF text.
TEST_F(StudioStringLoad, PathLoadOfExtensionlessMjcfFileSucceeds)
{
	const std::string path = (dir_ / "model_without_extension").string();
	WriteFile(path, kLoadedModel);

	backend_.ControlQueueModelStringLoad(path);
	EXPECT_EQ(backend_.ControlOperationalStatus(), 1);
	ASSERT_TRUE(PumpUntilReady());

	EXPECT_TRUE(backend_.ControlLoadResult(nullptr, 0)) << LoadError();
	EXPECT_TRUE(HasBody("cart"));
	EXPECT_FALSE(HasBody("ball"));
}

// Without a model extension a missing file is indistinguishable from MJCF text, so it fails as unparseable text.
TEST_F(StudioStringLoad, FailedPathLoadOfMissingFileWithoutExtensionKeepsPriorModel)
{
	mjModel *const model_before       = model();
	const std::uint64_t change_before = AppTestPeer::ModelChange(*app_);

	backend_.ControlQueueModelStringLoad((dir_ / "missing_model_without_extension").string());
	ASSERT_TRUE(PumpUntilReady());

	EXPECT_EQ(backend_.ControlOperationalStatus(), 0);
	EXPECT_FALSE(backend_.ControlLoadResult(nullptr, 0));
	EXPECT_NE(LoadError(), "");
	ExpectPriorModelStillSteps(model_before, change_before);
}

TEST_F(StudioStringLoad, EmptyStringLoadIsRefusedWithoutTouchingTheModel)
{
	mjModel *const model_before       = model();
	const std::uint64_t change_before = AppTestPeer::ModelChange(*app_);

	backend_.ControlQueueModelStringLoad("");

	EXPECT_EQ(backend_.ControlOperationalStatus(), 0);
	EXPECT_FALSE(backend_.ControlLoadResult(nullptr, 0)) << "an empty model is a reload request, not a load";
	ExpectPriorModelStillSteps(model_before, change_before);
}

TEST_F(StudioStringLoad, SecondStringLoadWhileOneIsInFlightIsRefused)
{
	backend_.ControlQueueModelStringLoad(kLoadedModel);
	ASSERT_EQ(backend_.ControlOperationalStatus(), 1);

	EXPECT_THROW(backend_.ControlQueueModelStringLoad(kStartModel), std::runtime_error);
	EXPECT_EQ(backend_.ControlOperationalStatus(), 1) << "the refused request did not disturb the one in flight";

	ASSERT_TRUE(PumpUntilReady());
	EXPECT_TRUE(backend_.ControlLoadResult(nullptr, 0));
	EXPECT_TRUE(HasBody("cart"));
}

// The file can vanish between the check on the calling thread and Studio's load. Studio then holds its empty model,
// which is Studio's own load contract; the caller must hear the failure and the status must not stay in flight.
TEST_F(StudioStringLoad, PathLoadThatFailsInStudioReportsFailureAndReturnsReady)
{
	const std::string path = (dir_ / "vanishing.xml").string();
	WriteFile(path, kLoadedModel);
	backend_.ControlQueueModelStringLoad(path);
	ASSERT_EQ(backend_.ControlOperationalStatus(), 1);
	fs::remove(path);

	ASSERT_TRUE(PumpUntilReady());
	EXPECT_FALSE(backend_.ControlLoadResult(nullptr, 0));
	EXPECT_NE(LoadError(), "");
	EXPECT_FALSE(HasBody("ball")) << "the prior model is gone: Studio dropped it before the load failed";
	EXPECT_EQ(backend_.ControlBorrowModel(), model()) << "the backend points at the live empty model, not the freed one";
}

TEST_F(StudioStringLoad, StringLoadInFlightFailsWhenTheHostShutsDown)
{
	backend_.ControlQueueModelStringLoad(kLoadedModel);
	ASSERT_EQ(backend_.ControlOperationalStatus(), 1);

	backend_.Close();

	EXPECT_EQ(backend_.ControlOperationalStatus(), 0) << "a caller never waits for a host that has stopped";
	EXPECT_FALSE(backend_.ControlLoadResult(nullptr, 0));
	EXPECT_THROW(backend_.ControlQueueModelStringLoad(kLoadedModel), std::logic_error);
}

TEST_F(StudioStringLoad, MaxModelStringLengthIsAFiniteBound)
{
	EXPECT_GT(backend_.ControlMaxModelStringLength(), sizeof(kLoadedModel));
	EXPECT_LT(backend_.ControlMaxModelStringLength(), std::size_t{ 1 } << 30);
}

} // namespace
