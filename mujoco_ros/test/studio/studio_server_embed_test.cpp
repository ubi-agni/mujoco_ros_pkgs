// Runs the Studio Simulation Server the way an embedding process (the Python bindings) does: on a worker thread,
// driven through the lent Core, stopped through quit_requested instead of a signal, twice in one process.

#include <mujoco_ros/middleware/middleware_core.hpp>
#include <mujoco_ros/studio/studio_server.hpp>

#include "middleware_fakes.hpp"

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <future>
#include <mutex>
#include <stdexcept>
#include <thread>

namespace {

using mujoco_ros::ModelLifecyclePhase;
using mujoco_ros::studio::StudioServerHandle;
using mujoco_ros::studio::StudioServerOptions;
using namespace std::chrono_literals;

class AtomicTimePublisher : public mujoco_ros::middleware::ITimePublisher
{
public:
	void PublishSimTime(mjtNum sim_time) override { last.store(sim_time); }
	std::atomic<double> last{ -1.0 };
};

template <typename Pred>
bool WaitUntil(Pred pred, std::chrono::milliseconds timeout)
{
	const auto deadline = std::chrono::steady_clock::now() + timeout;
	while (!pred()) {
		if (std::chrono::steady_clock::now() > deadline) {
			return false;
		}
		std::this_thread::sleep_for(5ms);
	}
	return true;
}

void IgnoreSignal(int) {}

void RunOneEmbeddedServer()
{
	mujoco_ros::middleware::test_support::FakeConfigSource config;
	AtomicTimePublisher clock;
	std::atomic<bool> quit{ false };
	std::atomic<StudioServerHandle *> handle{ nullptr };
	std::atomic<bool> quitting_called{ false };

	mujoco_ros::RuntimeOptionsPatch patch;
	patch.timestep = 0.003;

	StudioServerOptions options;
	options.gfx_mode        = "opengl_headless";
	options.modelfile       = TEST_MODEL_FILE;
	options.start_paused    = true;
	options.config_source   = &config;
	options.time_publisher  = &clock;
	options.runtime_options = patch;
	options.handle_signals  = false;
	options.quit_requested  = [&quit] { return quit.load(); };
	options.on_ready        = [&handle](StudioServerHandle &h) { handle.store(&h); };
	options.on_quitting     = [&handle, &quitting_called] {
      handle.store(nullptr);
      quitting_called.store(true);
	};

	std::packaged_task<int()> task([&options] { return mujoco_ros::studio::RunStudioServer(options); });
	auto exited = task.get_future();
	std::thread worker(std::move(task));

	const bool ready = WaitUntil([&] { return handle.load() != nullptr; }, 20s);
	if (ready) {
		auto &core = handle.load()->core();
		EXPECT_TRUE(WaitUntil(
		    [&] { return core.GetControlSnapshot().model_lifecycle == ModelLifecyclePhase::kOperational; }, 10s));

		const auto options_result = core.GetRuntimeOptions();
		ASSERT_TRUE(options_result.ok());
		EXPECT_DOUBLE_EQ(options_result.effective->timestep, 0.003);

		handle.load()->SetRealTimeFactor(0.5);
		EXPECT_DOUBLE_EQ(handle.load()->RealTimeFactor(), 0.5);
		EXPECT_THROW(handle.load()->SetRealTimeFactor(0.0), std::invalid_argument);
		EXPECT_THROW(handle.load()->SetRealTimeFactor(1.5), std::invalid_argument);
		EXPECT_THROW(handle.load()->SetRealTimeFactor(0.3), std::invalid_argument);
		EXPECT_DOUBLE_EQ(handle.load()->RealTimeFactor(), 0.5);

		const double before = clock.last.load();
		EXPECT_TRUE(core.Step(4, true));
		EXPECT_TRUE(WaitUntil([&] { return clock.last.load() >= before + 4 * 0.003 - 1e-9; }, 5s))
		    << "sim time " << clock.last.load() << " after 4 steps from " << before;
	}

	quit.store(true);
	if (exited.wait_for(20s) != std::future_status::ready) {
		worker.detach();
		FAIL() << "Studio did not quit through quit_requested";
	}
	worker.join();
	ASSERT_TRUE(ready) << "the embedded server never reported ready";
	EXPECT_EQ(exited.get(), 0);
	EXPECT_TRUE(quitting_called.load());
	EXPECT_EQ(handle.load(), nullptr);
}

TEST(StudioServerEmbedding, RunsOnWorkerThreadsSequentiallyAndKeepsProcessSignals)
{
	ASSERT_EQ(setenv("HOME", TEST_STUDIO_HOME, 1), 0);
	struct sigaction ours = {};
	ours.sa_handler       = &IgnoreSignal;
	ASSERT_EQ(sigaction(SIGTERM, &ours, nullptr), 0);

	RunOneEmbeddedServer();
	RunOneEmbeddedServer();

	struct sigaction after = {};
	ASSERT_EQ(sigaction(SIGTERM, nullptr, &after), 0);
	EXPECT_EQ(after.sa_handler, &IgnoreSignal) << "the embedded server replaced the process SIGTERM handler";
}

} // namespace
