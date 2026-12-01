#include <mujoco_ros/studio/studio_server.hpp>

#include <mujoco_ros/middleware/middleware_core.hpp>
#include <mujoco_ros/plugin_adapter.hpp>
#include <mujoco_ros/rendering/offscreen_host.hpp>
#include <mujoco_ros/rendering/render_backend_interface.hpp>
#include <mujoco_ros/studio/initial_load.hpp>
#include <mujoco_ros/studio/studio_adapter.hpp>
#include <mujoco_ros/studio/studio_control_backend.hpp>
#include <studio/launcher.h>
#include <studio/sim/sim_control.h>

#include <csignal>
#include <cstdio>
#include <exception>
#include <memory>
#include <stdexcept>
#include <vector>

namespace mujoco_ros::studio {

namespace {

class NoPluginFactory : public IPluginAdapterFactory
{
public:
	std::vector<std::unique_ptr<IPluginAdapter>> CreateAdapters() override { return {}; }
};

struct TempFile
{
	std::string path;
	~TempFile()
	{
		if (!path.empty()) {
			std::remove(path.c_str());
		}
	}
};

} // namespace

void StudioServerHandle::SetRealTimeFactor(double rt_factor)
{
	backend_.SetRealTimeFactor(rt_factor);
}

double StudioServerHandle::RealTimeFactor() const
{
	return backend_.RealTimeFactor();
}

int RunStudioServer(const StudioServerOptions &options)
{
	if (options.config_source == nullptr || options.time_publisher == nullptr) {
		throw std::invalid_argument("RunStudioServer: a config source and a time publisher are required");
	}
	const char *prefix = options.log_prefix.c_str();
	if (options.sim_time_rewind) {
		std::fprintf(stderr,
		             "%s WARN: sim_time_rewind enabled: sim time follows the state, so reload, history scrub and step "
		             "back move /clock backwards. ROS 2 /clock consumers, recorders and controllers that assume "
		             "monotonic time may misbehave.\n",
		             prefix);
	} else {
		std::printf("%s sim_time_rewind disabled: /clock stays monotonic (reload keeps the time, history scrub moves "
		            "it forward)\n",
		            prefix);
		std::fflush(stdout);
	}

	InitialLoad load;
	try {
		load = ResolveInitialLoad(options.modelfile, options.bundle);
	} catch (const std::exception &e) {
		std::fprintf(stderr, "%s initial load failed: %s\n", prefix, e.what());
		return 1;
	}
	const TempFile temp_file{ load.temp_file };

	StudioControlBackend backend(options.eval_mode, options.log_debug);
	// Plugins hold offscreen cameras and come from the factory, so both outlive the Core that owns the plugins.
	// Backend construction is inert; the offscreen context starts with the first render turn, which needs a consumer.
	rendering::OffscreenHost offscreen(rendering::CreateRenderBackend());
	std::unique_ptr<IPluginAdapterFactory> factory;
	middleware::MiddlewareCore core(backend);
	core.AttachPorts(*options.config_source, *options.time_publisher);
	core.SetAdminHash(options.admin_hash);
	if (options.runtime_options) {
		core.SetPendingRuntimeOptionsPatch(*options.runtime_options);
	}
	factory = options.plugin_factory ? options.plugin_factory(core, offscreen) : std::make_unique<NoPluginFactory>();
	if (!factory) {
		throw std::invalid_argument("RunStudioServer: the plugin factory builder returned no factory");
	}
	core.AttachPluginFactory(*factory);
	StudioAdapter adapter(core, backend, offscreen, options.sim_time_rewind);
	// Queued until the first physics update, which drains it before Studio's first step.
	if (options.start_paused.has_value()) {
		core.SetPaused(*options.start_paused, false);
	}

	StudioServerHandle handle(core, backend);
	bool ready = false;
	mujoco::studio::LauncherConfig config;
	config.gfx_mode       = options.gfx_mode;
	config.model_file     = load.model_file;
	config.handle_signals = options.handle_signals;
	config.quit_requested = options.quit_requested;
	config.log_debug      = options.log_debug;
	config.may_mutate     = adapter.ViewerMutationGuard(adapter.NativeViewerId());
	config.viewer_role    = [&adapter] { return adapter.ViewerRoleStatus(adapter.NativeViewerId()); };
	config.take_control   = [&adapter] { return adapter.NativeViewerTakeControl(); };
	config.on_app_created = [&adapter](mujoco::studio::SimControl &port) { adapter.AttachSimControl(port); };
	config.on_app_ready   = [&](mujoco::studio::SimControl &) {
      // A paused start never steps, so nothing else would announce the loaded model's time.
      if (options.start_paused.value_or(false) && !load.model_file.empty()) {
         options.time_publisher->PublishSimTime(0);
      }
      std::printf("%s ready (%s)\n", prefix, load.model_file.empty() ? "empty scene" : load.model_file.c_str());
      std::fflush(stdout);
      ready = true;
      if (options.on_ready) {
         options.on_ready(handle);
      }
	};
	config.on_app_quitting = [&] {
		// Studio joins its physics thread after this; a physics step blocked on a render turn must wake first.
		offscreen.Shutdown();
		if (ready && options.on_quitting) {
			options.on_quitting();
		}
	};

	if (options.handle_signals) {
		// Studio's SDL window turns SIGINT/SIGTERM into a clean quit, but only installs its handlers
		// when the signals have default disposition. Shells start background jobs with SIGINT ignored.
		std::signal(SIGINT, SIG_DFL);
		std::signal(SIGTERM, SIG_DFL);
	}

	char arg0[]  = "mujoco_server";
	char *args[] = { arg0, nullptr };
	const int rc = mujoco::studio::LaunchStudio(1, args, config);
	adapter.Shutdown();
	return rc;
}

} // namespace mujoco_ros::studio
