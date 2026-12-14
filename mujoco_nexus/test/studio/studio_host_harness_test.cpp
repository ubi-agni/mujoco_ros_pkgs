// The ROS-free Studio embed harness: the Handle* bodies reach a live Studio host without a middleware.

#include <mujoco_nexus/middleware/middleware_core.hpp>
#include <mujoco_nexus/studio/control_api_service.hpp>
#include <mujoco_nexus/studio/studio_host_harness.hpp>
#include <mujoco_nexus/studio/studio_server.hpp>

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>

namespace {

using mujoco_nexus::studio::HandleGetSimInfo;
using mujoco_nexus::studio::HandleSetPause;
using mujoco_nexus::studio::testing::StudioHostHarness;
using mujoco_nexus::studio::testing::StudioHostHarnessOptions;
using namespace std::chrono_literals;

StudioHostHarnessOptions DefaultWorldOptions()
{
	StudioHostHarnessOptions options;
	options.modelfile = TEST_MODEL_FILE;
	return options;
}

class StudioHostHarnessTest : public ::testing::Test
{
protected:
	void SetUp() override { ASSERT_EQ(setenv("HOME", TEST_STUDIO_HOME, 1), 0); }
	void TearDown() override { harness_.Shutdown(); }

	StudioHostHarness harness_;
};

// Flavors without camera planes (DDS, the plain server) derive render_backend from this.
TEST(StudioHostGfxMode, HeadlessNamesAreWindowless)
{
	using mujoco_nexus::studio::IsHeadlessGfxMode;
	EXPECT_TRUE(IsHeadlessGfxMode("vulkan_software"));
	EXPECT_TRUE(IsHeadlessGfxMode("opengl_headless"));
	EXPECT_TRUE(IsHeadlessGfxMode("opengl_software"));
	EXPECT_FALSE(IsHeadlessGfxMode("vulkan"));
	EXPECT_FALSE(IsHeadlessGfxMode("opengl"));
	EXPECT_FALSE(IsHeadlessGfxMode(""));
}

// A headless host without camera planes creates no renderer, so it starts with no display and no Vulkan driver at
// all. The loader sees no ICD (set before anything loads it); a Filament start would fail the Vulkan probe.
TEST_F(StudioHostHarnessTest, HeadlessStartsWithoutDisplayAndWithoutVulkanIcd)
{
	ASSERT_EQ(setenv("VK_ICD_FILENAMES", "/nonexistent/no_vulkan_icd.json", 1), 0);
	ASSERT_EQ(setenv("VK_DRIVER_FILES", "/nonexistent/no_vulkan_icd.json", 1), 0);
	ASSERT_EQ(unsetenv("DISPLAY"), 0);
	ASSERT_EQ(unsetenv("WAYLAND_DISPLAY"), 0);
	harness_.Start(DefaultWorldOptions());
	EXPECT_TRUE(harness_.ready());
}

TEST_F(StudioHostHarnessTest, HandleSetPauseDrivesTheLiveHost)
{
	harness_.Start(DefaultWorldOptions());
	ASSERT_TRUE(harness_.ready());
	auto &core = harness_.handle().core();

	const auto before = HandleGetSimInfo(core);
	ASSERT_TRUE(before.success) << before.message;
	EXPECT_TRUE(before.info.model_valid);
	EXPECT_TRUE(before.info.paused);

	const auto unpause = HandleSetPause(core, false, "");
	ASSERT_TRUE(unpause.success) << unpause.message;
	const auto running = HandleGetSimInfo(core);
	ASSERT_TRUE(running.success) << running.message;
	EXPECT_FALSE(running.info.paused);

	ASSERT_TRUE(HandleSetPause(core, true, "").success);
	EXPECT_TRUE(HandleGetSimInfo(core).info.paused);
}

TEST_F(StudioHostHarnessTest, EvalModeRefusesAPauseWithAWrongAdminHashOnTheLiveHost)
{
	auto options       = DefaultWorldOptions();
	options.eval_mode  = true;
	options.admin_hash = "secret";
	harness_.Start(options);
	auto &core = harness_.handle().core();

	// Only pausing is gated: unpausing a host an authorized client paused is not an escape.
	ASSERT_TRUE(HandleSetPause(core, false, "").success);
	EXPECT_FALSE(HandleSetPause(core, true, "wrong").success);
	EXPECT_FALSE(HandleGetSimInfo(core).info.paused) << "a refused pause request reached the host";
	EXPECT_TRUE(HandleSetPause(core, true, "secret").success);
	EXPECT_TRUE(HandleGetSimInfo(core).info.paused);
}

TEST_F(StudioHostHarnessTest, FailedLoadNeverReportsReady)
{
	StudioHostHarnessOptions options;
	options.modelfile = "/nonexistent/no_such_model.xml";
	EXPECT_THROW(harness_.Start(options), std::runtime_error);
	EXPECT_FALSE(harness_.ready());
	EXPECT_THROW(harness_.handle(), std::runtime_error);
}

// A server thread that ignores quit must not be handed to the next Start: Shutdown fails loud and the harness starts
// over with fresh state.
TEST_F(StudioHostHarnessTest, ShutdownFailsLoudWhenServerIgnoresQuitAndAllowsRestart)
{
	auto gate            = std::make_shared<std::atomic<bool>>(false);
	auto options         = DefaultWorldOptions();
	options.stop_timeout = 300ms;
	options.quit_gate    = gate;
	harness_.Start(options);
	ASSERT_TRUE(harness_.ready());

	EXPECT_THROW(harness_.Shutdown(), std::runtime_error);
	EXPECT_FALSE(harness_.ready());
	// Studio allows one adapter at a time, so a fresh Start is refused until the abandoned server has released it;
	// retry only that refusal and only for a bounded time.
	gate->store(true);

	const auto deadline = std::chrono::steady_clock::now() + 20s;
	bool started        = false;
	while (!started) {
		try {
			harness_.Start(DefaultWorldOptions());
			started = true;
		} catch (const std::runtime_error &e) {
			ASSERT_NE(std::string(e.what()).find("only one adapter"), std::string::npos) << e.what();
			ASSERT_LT(std::chrono::steady_clock::now(), deadline) << "the abandoned server never released the adapter";
			std::this_thread::sleep_for(100ms);
		}
	}
	EXPECT_TRUE(harness_.ready());
}

} // namespace
