#include <gtest/gtest.h>
#include <mujoco_nexus/studio/startup_settings.hpp>

#include <stdexcept>
#include <string>
#include <vector>

namespace {

using mujoco_nexus::studio::ChainOnQuitting;
using mujoco_nexus::studio::ChainOnReady;
using mujoco_nexus::studio::ResolveGfxMode;
using mujoco_nexus::studio::StartupSettings;
using mujoco_nexus::studio::StudioServerOptions;
using mujoco_nexus::studio::ToStudioServerOptions;

TEST(StartupSettings, DefaultsStartPausedWithAWindowAndNoHooks)
{
	const StudioServerOptions options = ToStudioServerOptions(StartupSettings{}, "");
	EXPECT_EQ(options.gfx_mode, "");
	EXPECT_TRUE(options.render_backend);
	ASSERT_TRUE(options.start_paused.has_value());
	EXPECT_TRUE(*options.start_paused);
	EXPECT_FALSE(options.eval_mode);
	EXPECT_FALSE(options.bundle.has_value());
	EXPECT_FALSE(options.on_ready);
	EXPECT_FALSE(options.on_quitting);
}

struct RenderCase
{
	const char *name;
	std::string gfx_mode;
	bool headless;
	bool camera_planes;
	std::string expected_gfx;
	bool expected_render_backend;
};

TEST(StartupSettings, HeadlessAndCameraPlanesDecideTheGraphicsModeAndRenderer)
{
	const std::vector<RenderCase> cases = {
		{ "windowed", "", false, false, "", true },
		{ "headless without cameras has no renderer", "", true, false, "vulkan_software", false },
		{ "headless with cameras needs the renderer", "", true, true, "vulkan_software", true },
		{ "an explicit mode wins over headless", "opengl", true, false, "opengl", true },
		{ "an explicit headless mode has no renderer", "vulkan_software", false, false, "vulkan_software", false },
		{ "an explicit headless mode with cameras", "opengl_headless", false, true, "opengl_headless", true },
	};
	for (const auto &c : cases) {
		StartupSettings settings;
		settings.gfx_mode      = c.gfx_mode;
		settings.headless      = c.headless;
		settings.camera_planes = c.camera_planes;
		const auto options     = ToStudioServerOptions(settings, "");
		EXPECT_EQ(options.gfx_mode, c.expected_gfx) << c.name;
		EXPECT_EQ(options.render_backend, c.expected_render_backend) << c.name;
		EXPECT_EQ(ResolveGfxMode(settings), c.expected_gfx) << c.name;
	}
}

TEST(StartupSettings, CarriesThePlainFieldsAcross)
{
	StartupSettings settings;
	settings.modelfile        = "/models/robot.xml";
	settings.unpause          = true;
	settings.eval_mode        = true;
	settings.sim_time_rewind  = true;
	settings.allow_web_active = false;
	settings.num_mj_threads   = 4;
	const auto options        = ToStudioServerOptions(settings, "secret");
	EXPECT_EQ(options.modelfile, "/models/robot.xml");
	ASSERT_TRUE(options.start_paused.has_value());
	EXPECT_FALSE(*options.start_paused);
	EXPECT_TRUE(options.eval_mode);
	EXPECT_EQ(options.admin_hash, "secret");
	EXPECT_TRUE(options.sim_time_rewind);
	EXPECT_FALSE(options.allow_web_active);
	EXPECT_EQ(options.num_mj_threads, 4);
}

TEST(StartupSettings, ABundleKeyBuildsADescriptionBundle)
{
	StartupSettings settings;
	settings.bundle["urdf.source"] = "file";
	settings.bundle["urdf.path"]   = "/models/robot.urdf";
	const auto options             = ToStudioServerOptions(settings, "");
	ASSERT_TRUE(options.bundle.has_value());
	EXPECT_EQ(options.bundle->urdf.path, "/models/robot.urdf");

	EXPECT_FALSE(ToStudioServerOptions(StartupSettings{}, "").bundle.has_value()) << "no source key, no bundle";
}

TEST(StartupSettings, RealtimeAndStepSettingsInstallHooksOnlyWhenSet)
{
	StartupSettings realtime;
	realtime.realtime_factor = 0.5;
	const auto with_realtime = ToStudioServerOptions(realtime, "");
	EXPECT_TRUE(with_realtime.on_ready);
	EXPECT_FALSE(with_realtime.on_quitting);

	StartupSettings steps;
	steps.exit_after_steps = 10;
	const auto with_steps  = ToStudioServerOptions(steps, "");
	EXPECT_TRUE(with_steps.on_ready);
	EXPECT_TRUE(with_steps.on_quitting);
}

TEST(StartupSettings, StepsThatCannotRunFailTheStartup)
{
	StartupSettings none;
	none.exit_after_steps = 0;
	EXPECT_THROW(ToStudioServerOptions(none, ""), std::invalid_argument);

	StartupSettings negative;
	negative.exit_after_steps = -3;
	EXPECT_THROW(ToStudioServerOptions(negative, ""), std::invalid_argument);

	StartupSettings running;
	running.exit_after_steps = 5;
	running.unpause          = true;
	EXPECT_THROW(ToStudioServerOptions(running, ""), std::invalid_argument);
}

TEST(StartupSettings, ChainedHooksKeepTheOrderAndTheEarlierHook)
{
	StudioServerOptions options;
	std::vector<std::string> calls;
	options.on_ready    = [&](mujoco_nexus::studio::StudioServerHandle &) { calls.push_back("first ready"); };
	options.on_quitting = [&] { calls.push_back("first quitting"); };
	ChainOnReady(options, [&](mujoco_nexus::studio::StudioServerHandle &) { calls.push_back("second ready"); });
	ChainOnQuitting(options, [&] { calls.push_back("second quitting"); });

	options.on_quitting();
	// A handle cannot be built without a host, so only the quitting hooks run here.
	EXPECT_EQ(calls, (std::vector<std::string>{ "second quitting", "first quitting" }));
	EXPECT_TRUE(options.on_ready);
}

TEST(StartupSettings, ChainingOntoAnEmptyOptionSetsTheHook)
{
	StudioServerOptions options;
	bool quit = false;
	ChainOnQuitting(options, [&] { quit = true; });
	options.on_quitting();
	EXPECT_TRUE(quit);
}

} // namespace
