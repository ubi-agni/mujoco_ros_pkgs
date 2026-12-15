#include <gtest/gtest.h>

#include <mujoco/mujoco.h>
#include <mujoco_nexus/middleware/middleware_core.hpp>
#include <mujoco_nexus/plugin_adapter.hpp>
#include <mujoco_nexus/rendering/offscreen_host.hpp>
#include <mujoco_nexus/rendering/render_backend_interface.hpp>
#include <mujoco_nexus/studio/studio_adapter.hpp>
#include <mujoco_nexus/studio/studio_control_backend.hpp>
#include <studio/launcher.h>
#include <studio/sim/sim_control.h>
#include <studio/ux/plugin.h>

#include <signal.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

namespace {

using namespace std::chrono_literals;
using mujoco::studio::ModelPlugin;
using mujoco::studio::SimControl;
using mujoco_nexus::rendering::OffscreenHost;
using mujoco_nexus::rendering::PlaneMask;
using mujoco_nexus::rendering::RenderStatus;
using Clock = std::chrono::steady_clock;

constexpr int kStepsWithoutConsumer = 50;
constexpr int kRenders              = 5;

struct RenderRecord
{
	std::mutex mutex;
	std::condition_variable changed;
	int entered = 0;
	int renders = 0;
	// While set, a render holds until RequestStop, like a hung GPU turn.
	bool hold         = false;
	bool stop_request = false;
	std::vector<double> times;
	std::vector<const mjData *> data;
};
RenderRecord record;

class RecordingBackend final : public mujoco_nexus::rendering::IRenderBackend
{
public:
	RenderStatus Initialize(const mjModel &, const mujoco_nexus::rendering::RenderConfiguration &) override
	{
		return RenderStatus::Ok();
	}
	RenderStatus Resize(const mujoco_nexus::rendering::RenderConfiguration &) override { return RenderStatus::Ok(); }
	RenderStatus Render(const mujoco_nexus::rendering::RenderSnapshot &snapshot,
	                    const mujoco_nexus::rendering::CameraDescriptor &, PlaneMask,
	                    mujoco_nexus::rendering::FrameBoundary &) override
	{
		std::unique_lock<std::mutex> lock(record.mutex);
		++record.entered;
		record.changed.wait(lock, [] { return !record.hold || record.stop_request; });
		if (record.stop_request) {
			return RenderStatus::Failure(mujoco_nexus::rendering::RenderStatusCode::kStopped, "stopped");
		}
		++record.renders;
		record.times.push_back(snapshot.data->time);
		record.data.push_back(snapshot.data.get());
		return RenderStatus::Ok();
	}
	void ShutdownOnRenderThread() override {}
	void RequestStop() override
	{
		std::lock_guard<std::mutex> lock(record.mutex);
		record.stop_request = true;
		record.changed.notify_all();
	}
};

struct NoConfig final : mujoco_nexus::middleware::IConfigSource
{
	std::optional<bool> GetBool(const std::string &) const override { return std::nullopt; }
	std::optional<int> GetInt(const std::string &) const override { return std::nullopt; }
	std::optional<double> GetDouble(const std::string &) const override { return std::nullopt; }
	std::optional<std::string> GetString(const std::string &) const override { return std::nullopt; }
	std::optional<std::vector<std::string>> GetStringList(const std::string &) const override { return std::nullopt; }
};

struct NoClock final : mujoco_nexus::middleware::ITimePublisher
{
	void PublishSimTime(mjtNum) override {}
};

class NoPlugins : public mujoco_nexus::IPluginAdapterFactory
{
public:
	std::vector<std::unique_ptr<mujoco_nexus::IPluginAdapter>> CreateAdapters() override { return {}; }
};

struct StudioProbe
{
	std::atomic<SimControl *> port{ nullptr };
	std::atomic<int> steps{ 0 };
	std::atomic<const mjData *> data{ nullptr };
};
StudioProbe studio;

template <typename Pred>
bool WaitFor(Pred pred, std::chrono::milliseconds timeout = 10s)
{
	const auto deadline = Clock::now() + timeout;
	while (!pred()) {
		if (Clock::now() > deadline) {
			return false;
		}
		std::this_thread::sleep_for(1ms);
	}
	return true;
}

int Renders()
{
	std::lock_guard<std::mutex> lock(record.mutex);
	return record.renders;
}

int Entered()
{
	std::lock_guard<std::mutex> lock(record.mutex);
	return record.entered;
}

struct QuitResult
{
	bool turn_held       = false;
	bool physics_blocked = false;
};

// Runs inside on_app_quitting, after Studio left its main loop and before it joins the physics thread. Parks the
// still-stepping physics thread in a blocked Submit, as a hung render turn would.
QuitResult HoldPhysicsInSubmit()
{
	QuitResult q;
	const int entered = Entered();
	{
		std::lock_guard<std::mutex> lock(record.mutex);
		record.hold = true;
	}
	q.turn_held = WaitFor([&] { return Entered() > entered; }, 5s);
	// The step after the held turn waits for it; give it time to get there.
	std::this_thread::sleep_for(100ms);
	const int steps = studio.steps;
	std::this_thread::sleep_for(200ms);
	q.physics_blocked = studio.steps == steps;
	return q;
}

struct DriveResult
{
	bool started             = false;
	int renders_no_consumer  = -1;
	bool opened              = false;
	bool rendered            = false;
	bool paused              = false;
	int renders_while_paused = -1;
};

DriveResult Drive(mujoco_nexus::middleware::MiddlewareCore &core, OffscreenHost &host)
{
	DriveResult r;
	if (!WaitFor([] { return studio.port.load() != nullptr && studio.steps >= kStepsWithoutConsumer; })) {
		return r;
	}
	r.started             = true;
	r.renders_no_consumer = Renders();

	try {
		host.OpenCamera("overview", std::chrono::nanoseconds(1), PlaneMask::kRgb);
		r.opened = true;
	} catch (const std::exception &) {
		return r;
	}
	r.rendered = WaitFor([] { return Renders() >= kRenders; });

	r.paused = core.TogglePaused(true, "", /*blocking=*/true);
	// A turn submitted by the last step may still be rendering when the pause lands.
	std::this_thread::sleep_for(100ms);
	const int mark = Renders();
	std::this_thread::sleep_for(300ms);
	r.renders_while_paused = Renders() - mark;
	// Quit while stepping, so physics is still submitting when Studio leaves its main loop.
	core.TogglePaused(false);
	return r;
}

TEST(StudioOffscreen, HostRendersStateCopiesOnlyForDueConsumers)
{
	ASSERT_EQ(setenv("HOME", TEST_STUDIO_HOME, 1), 0);

	mujoco_nexus::studio::StudioControlBackend backend(/*eval_mode=*/false);
	mujoco_nexus::middleware::MiddlewareCore core(backend);
	NoConfig no_config;
	NoClock no_clock;
	core.AttachPorts(no_config, no_clock);
	NoPlugins factory;
	core.AttachPluginFactory(factory);
	OffscreenHost host(std::make_unique<RecordingBackend>());
	mujoco_nexus::studio::StudioAdapter adapter(core, backend, host, /*sim_time_rewind=*/false);

	ModelPlugin probe;
	probe.name      = "studio_offscreen_test.probe";
	probe.post_step = [](ModelPlugin *, const mjModel *, mjData *d) {
		studio.data.store(d);
		++studio.steps;
	};
	mujoco::studio::RegisterPlugin(probe);

	std::atomic<bool> request_quit{ false };
	mujoco::studio::LauncherConfig config;
	config.window_width   = 320;
	config.window_height  = 240;
	config.model_file     = TEST_MODEL_FILE;
	config.gfx_mode       = "vulkan_software";
	config.handle_signals = false;
	config.quit_requested = [&request_quit] { return request_quit.load(); };
	config.on_app_ready   = [&adapter](SimControl &port) {
      adapter.AttachSimControl(port);
      studio.port.store(&port);
	};

	QuitResult quit;
	std::atomic<bool> launch_returned{ false };
	config.on_app_quitting = [&] {
		quit = HoldPhysicsInSubmit();
		// The production hook (RunStudioServer).
		host.Shutdown();
	};

	DriveResult result;
	std::thread driver([&] {
		result = Drive(core, host);
		request_quit.store(true);
		// Without the quit hook's wake, Studio's physics join never returns; fail instead of hanging until ctest
		// kills the test.
		if (!WaitFor([&] { return launch_returned.load(); }, 20s)) {
			std::fprintf(stderr, "LaunchStudio did not return: the quit hook did not wake the blocked physics thread\n");
			std::_Exit(3);
		}
	});
	char arg0[]         = "studio_offscreen_test";
	char *argv[]        = { arg0, nullptr };
	const int exit_code = mujoco::studio::LaunchStudio(1, argv, config);
	launch_returned     = true;
	driver.join();
	adapter.Shutdown();
	ASSERT_EQ(exit_code, 0);

	ASSERT_TRUE(result.started) << "Studio never stepped";
	EXPECT_EQ(result.renders_no_consumer, 0) << "no consumer must mean no render turn";
	ASSERT_TRUE(result.opened) << "the host has no 'overview' camera for the Studio model";
	ASSERT_TRUE(result.rendered) << "a due consumer must render while Studio steps";
	EXPECT_TRUE(result.paused);
	EXPECT_EQ(result.renders_while_paused, 0) << "a paused Studio submits nothing";
	EXPECT_TRUE(quit.turn_held) << "no render turn started after Studio left its main loop";
	EXPECT_TRUE(quit.physics_blocked) << "physics was not blocked in Submit when the quit hook woke it";

	std::lock_guard<std::mutex> lock(record.mutex);
	for (std::size_t i = 0; i < record.times.size(); ++i) {
		EXPECT_GT(record.times[i], 0.0) << "render " << i << " is not from a completed step";
		EXPECT_NE(record.data[i], studio.data.load()) << "render " << i << " read Studio's live mjData";
		if (i > 0) {
			EXPECT_GT(record.times[i], record.times[i - 1]) << "renders must follow the stepped time";
		}
	}
}

} // namespace
