#include <mujoco_nexus/studio/studio_host_harness.hpp>

#include <mujoco_nexus/middleware/i_config_source.hpp>
#include <mujoco_nexus/middleware/i_time_publisher.hpp>
#include <mujoco_nexus/middleware/middleware_core.hpp>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace mujoco_nexus::studio::testing {
namespace {

class NoConfigSource : public middleware::IConfigSource
{
public:
	std::optional<bool> GetBool(const std::string &) const override { return std::nullopt; }
	std::optional<int> GetInt(const std::string &) const override { return std::nullopt; }
	std::optional<double> GetDouble(const std::string &) const override { return std::nullopt; }
	std::optional<std::string> GetString(const std::string &) const override { return std::nullopt; }
	std::optional<std::vector<std::string>> GetStringList(const std::string &) const override { return std::nullopt; }
};

class NoTimePublisher : public middleware::ITimePublisher
{
public:
	void PublishSimTime(mjtNum) override {}
};

} // namespace

struct StudioHostHarness::Impl
{
	NoConfigSource config;
	NoTimePublisher clock;
	StudioServerOptions server_options;
	std::thread server_thread;
	std::atomic<bool> finished{ false };
	int exit_code = 0;
	std::exception_ptr error;
	std::atomic<bool> quit{ false };
	std::atomic<bool> ready{ false };
	/// Set by on_ready; the harness is only `ready` once the first plugin rebind has also run.
	std::atomic<bool> app_ready{ false };
	StudioServerHandle *handle = nullptr;
	std::chrono::milliseconds stop_timeout{ 10000 };
	std::shared_ptr<std::atomic<bool>> quit_gate;

	/// True when the server thread ended. Quit is polled only once the server is ready, so a server that never gets
	/// ready may not end within the bound; the thread is then abandoned and false is returned.
	bool Stop()
	{
		quit.store(true);
		const auto deadline = std::chrono::steady_clock::now() + stop_timeout;
		while (server_thread.joinable() && !finished.load() && std::chrono::steady_clock::now() < deadline) {
			std::this_thread::sleep_for(std::chrono::milliseconds(10));
		}
		const bool ended = finished.load() || !server_thread.joinable();
		if (server_thread.joinable()) {
			ended ? server_thread.join() : server_thread.detach();
		}
		ready.store(false);
		app_ready.store(false);
		handle = nullptr;
		return ended;
	}
};

StudioHostHarness::StudioHostHarness() : impl_(std::make_unique<Impl>()) {}

StudioHostHarness::~StudioHostHarness()
{
	// A destructor must not throw, and a zombie server thread would corrupt the next test in the process, so a failed
	// stop ends the process loudly instead of being swallowed.
	try {
		Shutdown();
	} catch (const std::exception &e) {
		std::fprintf(stderr, "FATAL: %s\n", e.what());
		std::abort();
	}
}

void StudioHostHarness::Start(StudioHostHarnessOptions options)
{
	if (impl_->server_thread.joinable()) {
		throw std::runtime_error("StudioHostHarness is already running");
	}

	Impl &impl        = *impl_;
	impl.quit         = false;
	impl.ready        = false;
	impl.app_ready    = false;
	impl.finished     = false;
	impl.error        = nullptr;
	impl.exit_code    = 0;
	impl.stop_timeout = options.stop_timeout;
	impl.quit_gate    = options.quit_gate;

	StudioServerOptions &server = impl.server_options;
	server                      = {};
	// The harness has no camera planes, so headless (render_backend off) creates no Filament and needs no Vulkan driver.
	server.gfx_mode       = options.headless ? "vulkan_software" : "";
	server.render_backend = !options.headless;
	server.modelfile      = options.modelfile;
	server.start_paused   = options.start_paused;
	server.eval_mode      = options.eval_mode;
	server.admin_hash     = options.admin_hash;
	server.config_source  = &impl.config;
	server.time_publisher = &impl.clock;
	server.handle_signals = false;
	server.quit_requested = [&impl] { return impl.quit.load() && (!impl.quit_gate || impl.quit_gate->load()); };
	server.on_ready       = [&impl](StudioServerHandle &handle) {
      impl.handle = &handle;
      impl.app_ready.store(true);
	};
	// Studio's main thread is the one that calls RunStudioServer, so it gets its own thread.
	impl.server_thread = std::thread([&impl] {
		try {
			impl.exit_code = RunStudioServer(impl.server_options);
		} catch (...) {
			impl.error = std::current_exception();
		}
		impl.ready.store(false);
		impl.app_ready.store(false);
		impl.finished.store(true);
	});

	const auto deadline = std::chrono::steady_clock::now() + options.start_timeout;
	// Plugins bind on the first DoUpdate after on_ready, so app readiness alone races the (empty) plugin load. The
	// Plugin Host reports an active Model Generation once LoadGeneration finished, also for zero plugins.
	auto plugins_bound = [&impl] {
		if (!impl.app_ready.load() || impl.handle == nullptr) {
			return false;
		}
		auto &core = impl.handle->core();
		if (core.plugin_generation().value() == 0) {
			return false;
		}
		try {
			(void)core.ActivePluginModelGeneration();
			return true;
		} catch (const std::runtime_error &) {
			return false; // LoadGeneration still running
		}
	};
	while (!plugins_bound() && !impl.finished.load() && std::chrono::steady_clock::now() < deadline) {
		std::this_thread::sleep_for(std::chrono::milliseconds(10));
	}
	if (!impl.finished.load() && plugins_bound()) {
		impl.ready.store(true);
		return;
	}

	std::string failure =
	    impl.app_ready.load() ?
	        "the server was ready but the first plugin rebind did not finish within the start timeout" :
	        "the server was not ready within the start timeout";
	if (impl.finished.load()) {
		impl.server_thread.join();
		failure = "the server ended with exit code " + std::to_string(impl.exit_code) + " before it was ready";
		try {
			if (impl.error) {
				std::rethrow_exception(impl.error);
			}
		} catch (const std::exception &e) {
			failure = std::string("the server failed to start: ") + e.what();
		}
	}
	if (!impl.Stop()) {
		// The abandoned server thread still uses this state, so it is leaked rather than destroyed.
		impl_.release();
		impl_ = std::make_unique<Impl>();
		failure += "; the server thread did not end after quit and was abandoned";
	}
	throw std::runtime_error("StudioHostHarness::Start: " + failure);
}

void StudioHostHarness::Shutdown()
{
	if (!impl_->Stop()) {
		// Same as Start's failure path: the abandoned server thread still uses this state, so it is leaked and the
		// harness starts over with a fresh one instead of handing a zombie to the next Start.
		impl_.release();
		impl_ = std::make_unique<Impl>();
		throw std::runtime_error(
		    "StudioHostHarness::Shutdown: the server thread did not end after quit and was abandoned");
	}
}

bool StudioHostHarness::ready() const
{
	return impl_->ready.load();
}

StudioServerHandle &StudioHostHarness::handle()
{
	if (!impl_->ready.load()) {
		throw std::runtime_error("StudioHostHarness is not ready");
	}
	return *impl_->handle;
}

} // namespace mujoco_nexus::studio::testing
