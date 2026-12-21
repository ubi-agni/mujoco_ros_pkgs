#include <mujoco_nexus/studio/studio_server.hpp>

#include <mujoco_nexus/middleware/middleware_core.hpp>
#include <mujoco_nexus/plugin_adapter.hpp>
#include <mujoco_nexus/rendering/offscreen_host.hpp>
#include <mujoco_nexus/rendering/render_backend_interface.hpp>
#include "dropped_model_files.hpp"
#include "reload_world_worker.hpp"
#include "web_stack.hpp"

#include <mujoco_nexus/studio/dropped_model.hpp>
#include <mujoco_nexus/studio/initial_load.hpp>
#include <mujoco_nexus/studio/studio_adapter.hpp>
#include <mujoco_nexus/studio/studio_control_backend.hpp>
#include <mujoco_nexus/studio/web/web_frame.hpp>
#include <mujoco_nexus/studio/web/web_viewer_listener.hpp>
#include <studio/hal/graphics_mode.h>
#include <studio/launcher.h>
#include <studio/sim/sim_control.h>

#include <atomic>
#include <csignal>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace mujoco_nexus::studio {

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

// Everything one running host owns, declared in the order it must exist; destruction runs in the reverse order, so
// each member outlives what depends on it:
//   - backend, then the offscreen host: plugins hold offscreen cameras and the Core uses the backend;
//   - factory before core: the factory outlives the Core that owns the plugins it built;
//   - adapter after the factory is attached to the core, because it reads the Core's plugin state when built;
//   - web_stack after the adapter, whose viewer registry the listener uses;
//   - reload_world_worker after core and backend, so it is joined before they go (adapter.Shutdown() releases a
//     waiting request first).
// Backend construction is inert; the offscreen context starts with the first render turn, which needs a consumer.
struct HostParts
{
	HostParts(const StudioServerOptions &options, const InitialLoad &load)
	    : initial_temp_file{ load.temp_file }
	    , backend(options.eval_mode, options.log_debug)
	    , offscreen(rendering::CreateRenderBackend())
	    , core(backend)
	{
		if (load.world_reload.has_value()) {
			backend.SetWorldReloadSession(*load.world_reload);
		}
		core.AttachPorts(*options.config_source, *options.time_publisher);
		// Before the plugin factory exists, so no plugin can load without it.
		core.SetDescriptionSnapshot(load.description);
		core.SetAdminHash(options.admin_hash);
		if (options.runtime_options) {
			core.SetPendingRuntimeOptionsPatch(*options.runtime_options);
		}
		factory = options.plugin_factory ? options.plugin_factory(core, offscreen) : std::make_unique<NoPluginFactory>();
		if (!factory) {
			throw std::invalid_argument("RunStudioServer: the plugin factory builder returned no factory");
		}
		core.AttachPluginFactory(*factory);
		adapter =
		    std::make_unique<StudioAdapter>(core, backend, offscreen, options.sim_time_rewind, options.allow_web_active);
		// Queued until the first physics update, which drains it before Studio's first step.
		if (options.start_paused.has_value()) {
			core.SetPaused(*options.start_paused, false);
		}
	}

	/// Starts the browser viewer when enabled. False, after printing why, when the listener cannot start.
	bool StartWebViewer(const StudioServerOptions &options)
	{
		if (!options.web_viewer || !options.web_viewer->enable) {
			return true;
		}
		try {
			web_stack = std::make_unique<WebStack>(*options.web_viewer, adapter->Viewers());
		} catch (const std::exception &e) {
			std::fprintf(stderr, "%s web viewer failed to start: %s\n", options.log_prefix.c_str(), e.what());
			return false;
		}
		web_stack->AttachTo(*adapter);
		return true;
	}

	const TempFile initial_temp_file;
	StudioControlBackend backend;
	rendering::OffscreenHost offscreen;
	std::unique_ptr<IPluginAdapterFactory> factory;
	middleware::MiddlewareCore core;
	std::unique_ptr<StudioAdapter> adapter;
	std::unique_ptr<WebStack> web_stack;
	ReloadWorldWorker reload_world_worker;
	DroppedModelFiles dropped_files;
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

void StudioServerHandle::WithBorrowedModel(const std::function<void(const mjModel *, const mjData *)> &body) const
{
	backend_.ControlWithPhysicsLock([&]() {
		const mjModel *model = backend_.ControlBorrowModel();
		const mjData *data   = backend_.ControlBorrowData();
		if (model == nullptr || data == nullptr) {
			throw std::runtime_error("Studio has no bound model right now (loading or empty)");
		}
		body(model, data);
	});
}

void StudioServerHandle::HoldPhysics(const std::function<void()> &body) const
{
	backend_.ControlHoldPhysics(body);
}

void StudioServerHandle::EditLive(const std::function<void(mjModel *, mjData *)> &body, bool edits_model) const
{
	backend_.ControlEditLive(body, edits_model);
}

void StudioServerHandle::ApplyDataEdits(const std::function<void(mjModel *, mjData *)> &apply) const
{
	backend_.ControlApplyDataEdits(apply);
}

std::uint64_t StudioServerHandle::ModelGeneration() const
{
	return backend_.ControlModelGeneration();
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

	// The flavor's resolver rides on the conversion options, for the startup description and for dropped models alike.
	std::optional<DescriptionBundle> startup_bundle = options.bundle;
	if (startup_bundle) {
		startup_bundle->package_resolver = options.package_resolver;
	}
	DescriptionBundle dropped_model_options = options.bundle.value_or(DescriptionBundle{});
	dropped_model_options.package_resolver  = options.package_resolver;

	InitialLoad load;
	try {
		load = options.resolve_initial_load ? options.resolve_initial_load() :
		                                      ResolveInitialLoad(options.modelfile, startup_bundle);
	} catch (const std::exception &e) {
		std::fprintf(stderr, "%s initial load failed: %s\n", prefix, e.what());
		return 1;
	}
	HostParts host(options, load);
	if (!host.StartWebViewer(options)) {
		return 1;
	}
	auto &backend             = host.backend;
	auto &offscreen           = host.offscreen;
	auto &core                = host.core;
	auto &adapter             = *host.adapter;
	auto &web_stack           = host.web_stack;
	auto &reload_world_worker = host.reload_world_worker;
	auto &dropped_files       = host.dropped_files;
	StudioServerHandle handle(core, backend, web_stack ? &web_stack->listener() : nullptr);
	bool ready = false;
	mujoco::studio::LauncherConfig config;
	config.gfx_mode       = options.gfx_mode;
	config.render_backend = options.render_backend;
	config.model_file     = load.model_file;
	config.handle_signals = options.handle_signals;
	config.num_mj_threads = options.num_mj_threads;
	// A plugin's RequestShutdown only flags the backend; the host must read it or it keeps running.
	config.quit_requested = [&backend, &options] {
		return backend.ShutdownRequested() || (options.quit_requested && options.quit_requested());
	};
	config.log_debug    = options.log_debug;
	config.may_mutate   = adapter.ViewerMutationGuard(adapter.NativeViewerId());
	config.viewer_role  = [&adapter] { return adapter.ViewerRoleStatus(adapter.NativeViewerId()); };
	config.take_control = [&adapter] { return adapter.NativeViewerTakeControl(); };
	// After the launcher settles gfx/hide_window: a headless host must not hold Native Active, so a remote-only host can
	// be operated from a browser.
	config.on_native_ui_settled   = [&adapter](bool visible) { adapter.NativeUiSettled(visible); };
	config.reload_world_available = [&backend] { return backend.HasWorldReloadSession(); };
	config.reload_world           = [&](std::function<void(std::string)> report_error) {
      // Calls the backend directly (not core.RequestReloadWorld) to keep the failure text for the load-error banner.
      const auto fail = [&backend, report_error](const std::string &what) {
         backend.ControlLogError("Reload world request rejected: " + what);
         report_error("Reload world failed (prior model kept): " + what);
      };
      if (!reload_world_worker.Submit([&backend] { backend.ControlRequestReloadWorld(); }, fail)) {
         backend.ControlLogWarn("Reload world already in progress; request ignored");
      }
	};
	if (load.world_reload.has_value()) {
		config.ensure_live_spec = [&backend](std::string &error) { return backend.ComposeLiveSpec(error); };
	}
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
	if (web_stack) {
		web_stack->WireLauncher(config, adapter,
		                        { dropped_model_options, dropped_files,
		                          [&backend](const std::string &what) { backend.ControlLogError(what); } });
	}
	std::exception_ptr web_error;
	config.on_app_quitting = [&] {
		adapter.CloseHandleAdmission();
		if (web_stack) {
			web_error = web_stack->Stop();
		}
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
	if (web_error) {
		std::rethrow_exception(web_error);
	}
	if (web_stack) {
		web_stack->ThrowIfFailed();
	}
	return rc;
}

bool IsHeadlessGfxMode(const std::string &gfx_mode)
{
	return mujoco::studio::IsHeadless(
	    mujoco::studio::GraphicsModeFromString(gfx_mode, mujoco::studio::GraphicsMode::FilamentOpenGl));
}

} // namespace mujoco_nexus::studio
