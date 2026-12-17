#include <mujoco_nexus/ros/studio/studio_ros_harness.hpp>

#if MJR_ROS_VERSION == ROS_2

#include <mujoco_nexus/middleware/middleware_core.hpp>
#include <mujoco_nexus/ros/studio/ros_studio_server.hpp>

#include <rclcpp/rclcpp.hpp>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <memory>
#include <stdexcept>
#include <thread>

namespace mujoco_nexus::ros::studio::testing {

using mujoco_nexus::studio::StudioServerHandle;

struct StudioRosHarness::Impl
{
	rclcpp::Node::SharedPtr node;
	std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor;
	std::thread spin_thread;
	std::thread server_thread;
	std::atomic<bool> finished{ false };
	int exit_code = 0;
	std::exception_ptr error;
	std::atomic<bool> quit{ false };
	std::atomic<bool> ready{ false };
	/// Set by on_ready; the harness is only `ready` once the first plugin rebind has also run.
	std::atomic<bool> app_ready{ false };
	StudioServerHandle *handle = nullptr;
	SensorHub *sensors         = nullptr;
	RosStudioEmbedding embedding;
	std::chrono::milliseconds stop_timeout{ 10000 };
	std::shared_ptr<std::atomic<bool>> quit_gate;
	std::shared_ptr<std::atomic<bool>> ready_gate;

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
		if (executor) {
			executor->cancel();
		}
		if (spin_thread.joinable()) {
			spin_thread.join();
		}
		ready.store(false);
		app_ready.store(false);
		handle  = nullptr;
		sensors = nullptr;
		return ended;
	}
};

StudioRosHarness::StudioRosHarness() : impl_(std::make_unique<Impl>()) {}

StudioRosHarness::~StudioRosHarness()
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

void StudioRosHarness::Start(StudioRosHarnessOptions options)
{
	if (impl_->server_thread.joinable()) {
		throw std::runtime_error("StudioRosHarness is already running");
	}
	if (!rclcpp::ok()) {
		rclcpp::init(0, nullptr);
	}

	rclcpp::NodeOptions node_options;
	node_options.automatically_declare_parameters_from_overrides(true);
	for (const auto &[name, value] : options.param_overrides) {
		node_options.append_parameter_override(name, value);
	}
	// Later overrides win, so the explicit fields beat param_overrides.
	node_options.append_parameter_override("modelfile", options.modelfile);
	node_options.append_parameter_override("headless", options.headless);
	node_options.append_parameter_override("unpause", !options.start_paused);

	Impl &impl     = *impl_;
	impl.node      = std::make_shared<rclcpp::Node>(options.node_name, node_options);
	impl.executor  = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
	impl.quit      = false;
	impl.ready     = false;
	impl.app_ready = false;
	impl.finished  = false;
	impl.error     = nullptr;
	impl.embedding = {};
	impl.executor->add_node(impl.node);
	impl.spin_thread = std::thread([&impl] { impl.executor->spin(); });

	impl.stop_timeout             = options.stop_timeout;
	impl.quit_gate                = options.quit_gate;
	impl.ready_gate               = options.ready_gate;
	impl.embedding.quit_requested = [&impl] { return impl.quit.load() && (!impl.quit_gate || impl.quit_gate->load()); };
	impl.embedding.on_ready       = [&impl](StudioServerHandle &handle, SensorHub &sensors) {
      impl.handle  = &handle;
      impl.sensors = &sensors;
      impl.app_ready.store(true);
	};
	// Studio's main thread is the one that calls RunRosStudioServer, so it gets its own thread.
	impl.server_thread = std::thread([&impl, admin_hash = options.admin_hash] {
		try {
			impl.exit_code = RunRosStudioServer(impl.node, impl.executor, admin_hash, &impl.embedding);
		} catch (...) {
			impl.error = std::current_exception();
		}
		impl.ready.store(false);
		impl.app_ready.store(false);
		impl.finished.store(true);
	});

	const auto deadline = std::chrono::steady_clock::now() + options.start_timeout;
	// Plugins bind on the first DoUpdate after on_ready (rebind_pending_), so app readiness alone races plugin load.
	// plugin_generation() bumps when the rebind *starts*, so it only says a rebind began. The Plugin Host reports an
	// active Model Generation once LoadGeneration finished (also for zero plugins or failed plugins).
	auto plugins_bound = [&impl] {
		if (impl.ready_gate && !impl.ready_gate->load()) {
			return false;
		}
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
	throw std::runtime_error("StudioRosHarness::Start: " + failure);
}

void StudioRosHarness::Shutdown()
{
	if (!impl_->Stop()) {
		// Same as Start's failure path: the abandoned server thread still uses this state, so it is leaked and the
		// harness starts over with a fresh one instead of handing a zombie to the next Start.
		impl_.release();
		impl_ = std::make_unique<Impl>();
		throw std::runtime_error(
		    "StudioRosHarness::Shutdown: the server thread did not end after quit and was abandoned");
	}
}

bool StudioRosHarness::ready() const
{
	return impl_->ready.load();
}

StudioServerHandle &StudioRosHarness::handle()
{
	if (!impl_->ready.load()) {
		throw std::runtime_error("StudioRosHarness is not ready");
	}
	return *impl_->handle;
}

SensorHub &StudioRosHarness::sensors()
{
	if (!impl_->ready.load()) {
		throw std::runtime_error("StudioRosHarness is not ready");
	}
	return *impl_->sensors;
}

std::string StudioRosHarness::server_namespace() const
{
	if (!impl_->node) {
		throw std::runtime_error("StudioRosHarness was never started");
	}
	return impl_->node->get_fully_qualified_name();
}

} // namespace mujoco_nexus::ros::studio::testing

#endif
