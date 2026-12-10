#pragma once

#include <mujoco_nexus/studio/studio_server.hpp>

#include <atomic>
#include <chrono>
#include <memory>
#include <string>

namespace mujoco_nexus::studio::testing {

struct StudioHostHarnessOptions
{
	/// Model the server loads at start.
	std::string modelfile;
	bool start_paused = true;
	bool headless     = true;
	bool eval_mode    = false;
	/// Empty outside eval mode.
	std::string admin_hash;
	/// How long Start waits for the server to become ready before it fails.
	std::chrono::milliseconds start_timeout{ 30000 };
	/// How long Shutdown waits for the server thread to end after quit before it is abandoned and Shutdown throws.
	std::chrono::milliseconds stop_timeout{ 10000 };
	/// Test seam for the stop-failure path: while it holds false the server ignores quit, so Shutdown cannot end it.
	/// Set it to true afterwards to let the abandoned (leaked) server thread end. Null in normal use.
	std::shared_ptr<std::atomic<bool>> quit_gate;
};

/// Runs the Simulation Server (RunStudioServer) inside the test process without a middleware, so a gtest can drive
/// the Middleware Core and the Handle* bodies through handle(). The server runs no plugins, reads no configuration and
/// publishes sim time nowhere.
class StudioHostHarness
{
public:
	StudioHostHarness();
	~StudioHostHarness();
	StudioHostHarness(const StudioHostHarness &)            = delete;
	StudioHostHarness &operator=(const StudioHostHarness &) = delete;

	/// Blocks until the Studio app is ready and the first plugin rebind has completed (with zero plugins). Throws
	/// std::runtime_error when the server ends first (failed load) or is not ready in time; the harness is then not
	/// ready and holds no thread.
	void Start(StudioHostHarnessOptions options);
	/// Quits the server and joins its thread. A no-op when not running. Fail-loud policy: when the server thread does
	/// not end within `stop_timeout` it is abandoned (leaked together with its state), the harness is reset to a fresh
	/// not-ready state, and std::runtime_error is thrown. The destructor cannot throw, so it prints to stderr and calls
	/// std::abort() in that case rather than let a zombie server thread corrupt the next test in the process.
	void Shutdown();
	bool ready() const;
	/// Valid after Start until Shutdown; use handle().core() for the Middleware Core.
	StudioServerHandle &handle();

private:
	struct Impl;
	std::unique_ptr<Impl> impl_;
};

} // namespace mujoco_nexus::studio::testing
