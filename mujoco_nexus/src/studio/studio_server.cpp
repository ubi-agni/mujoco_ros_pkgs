#include <mujoco_nexus/studio/studio_server.hpp>

#include <mujoco_nexus/middleware/middleware_core.hpp>
#include <mujoco_nexus/plugin_adapter.hpp>
#include <mujoco_nexus/rendering/offscreen_host.hpp>
#include <mujoco_nexus/rendering/render_backend_interface.hpp>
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

// The listener closes a browser whose unsent messages exceed its per-socket limit; a message that cannot fit would
// never arrive, so it is an error here rather than a disconnect there. A `/state` socket queues at most one payload.
// A `/ui` socket can hold two batches: an ack timeout reopens the window while the previous batch is still unsent.
constexpr std::size_t kMaxStatePayloadBytes = web::WebViewerListener::kMaxQueuedBytesPerSocket;
constexpr std::size_t kMaxUiBatchBytes      = web::WebViewerListener::kMaxQueuedBytesPerSocket / 2;

void CheckSendable(std::size_t bytes, std::size_t limit, const char *what)
{
	if (bytes > limit) {
		throw std::runtime_error(std::string("web viewer: a ") + what + " of " + std::to_string(bytes) +
		                         " bytes exceeds its per-browser limit of " + std::to_string(limit) + " bytes");
	}
}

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

	InitialLoad load;
	try {
		load = options.resolve_initial_load ? options.resolve_initial_load() :
		                                      ResolveInitialLoad(options.modelfile, options.bundle);
	} catch (const std::exception &e) {
		std::fprintf(stderr, "%s initial load failed: %s\n", prefix, e.what());
		return 1;
	}
	const TempFile temp_file{ load.temp_file };

	StudioControlBackend backend(options.eval_mode, options.log_debug);
	if (load.world_reload.has_value()) {
		backend.SetWorldReloadSession(*load.world_reload);
	}
	// Plugins hold offscreen cameras and come from the factory, so both outlive the Core that owns the plugins.
	// Backend construction is inert; the offscreen context starts with the first render turn, which needs a consumer.
	rendering::OffscreenHost offscreen(rendering::CreateRenderBackend());
	std::unique_ptr<IPluginAdapterFactory> factory;
	middleware::MiddlewareCore core(backend);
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
	StudioAdapter adapter(core, backend, offscreen, options.sim_time_rewind, options.allow_web_active);
	// Queued until the first physics update, which drains it before Studio's first step.
	if (options.start_paused.has_value()) {
		core.SetPaused(*options.start_paused, false);
	}

	// Declared after the adapter, whose registry the listener uses; the publisher, which feeds the listener, after it.
	std::unique_ptr<web::WebViewerListener> listener;
	std::unique_ptr<web::WebStatePublisher> publisher;
	if (options.web_viewer && options.web_viewer->enable) {
		listener = std::make_unique<web::WebViewerListener>(*options.web_viewer, adapter.Viewers());
		try {
			listener->Start();
		} catch (const std::exception &e) {
			std::fprintf(stderr, "%s web viewer failed to start: %s\n", prefix, e.what());
			return 1;
		}
		publisher = std::make_unique<web::WebStatePublisher>(web::WebStatePublisher::Sink{
		    .set_model = [&listener](std::vector<std::byte> bundle) { return listener->SetModel(std::move(bundle)); },
		    .publish_state =
		        [&listener](std::vector<std::byte> payload) {
			        CheckSendable(payload.size(), kMaxStatePayloadBytes, "state payload");
			        listener->PublishState(std::move(payload));
		        },
		    .client_count = [&listener] { return listener->ClientCount(); } });
		adapter.AttachWebPublisher(*publisher);
	}

	// The UI thread installs the reloaded model, so the blocking request runs on a worker; one at a time.
	// Declared after the core and backend, so it is joined before they go; adapter.Shutdown() releases a waiting one.
	struct ReloadWorldWorker
	{
		std::mutex mutex;
		std::thread thread;
		std::atomic<bool> running{ false };
		~ReloadWorldWorker()
		{
			if (thread.joinable()) {
				thread.join();
			}
		}
	} reload_world_worker;
	StudioServerHandle handle(core, backend, listener.get());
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
      std::lock_guard<std::mutex> lock(reload_world_worker.mutex);
      if (reload_world_worker.running.exchange(true)) {
         backend.ControlLogWarn("Reload world already in progress; request ignored");
         return;
      }
      // Calls the backend directly (not core.RequestReloadWorld) to keep the failure text for the load-error banner.
      const auto fail = [&backend, report_error](const std::string &what) {
         backend.ControlLogError("Reload world request rejected: " + what);
         report_error("Reload world failed (prior model kept): " + what);
      };
      try {
         if (reload_world_worker.thread.joinable()) {
            reload_world_worker.thread.join();
         }
         reload_world_worker.thread = std::thread([&, fail] {
            try {
               backend.ControlRequestReloadWorld();
            } catch (const std::exception &e) {
               fail(e.what());
            }
            reload_world_worker.running = false;
         });
      } catch (const std::exception &e) {
         // The worker never started, so nothing else would clear the flag.
         reload_world_worker.running = false;
         fail(e.what());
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
	if (listener) {
		using UiHolder                = web::WebViewerListener;
		config.web_ui.enable          = true;
		config.web_ui.may_mutate      = adapter.ViewerMutationGuard(UiHolder::kUiHolderId);
		config.web_ui.viewer_role     = [&adapter] { return adapter.ViewerRoleStatus(UiHolder::kUiHolderId); };
		config.web_ui.on_port_ready   = [&listener](mujoco::studio::WebUiPort *port) { listener->AttachUiPort(port); };
		config.web_ui.on_port_closing = [&listener] { listener->DetachUiPort(); };
		config.web_ui.window_open     = [&] {
         // Asked every frame, so a failed state worker ends the server as soon as a failed listener would.
         publisher->ThrowIfFailed();
         return listener->UiWindowOpen();
		};
		// Only the Active holder's browser moves the camera itself; a Passive holder's camera still reaches the browser
		// through the stream, moved by the host. A message that waited while the holder lost Active is discarded.
		config.web_ui.adopt_client_camera = [&](mjvCamera &camera) {
			const bool active  = adapter.ViewerRoleStatus(UiHolder::kUiHolderId).active;
			const auto message = listener->TakeClientCamera();
			if (active && message) {
				publisher->AdoptClientCamera(camera, *message);
			}
			return active;
		};
		config.web_ui.publish_camera = [&publisher](const mujoco::studio::WebCameraView *view) {
			if (view == nullptr) {
				publisher->ClearControllerView();
			} else {
				publisher->SetControllerView(*view->camera, view->camera_index, view->mouse_focus, view->keyboard_focus);
			}
		};
		// Every Web state follows the Active viewer's visualization, whichever kind holds Active.
		config.web_ui.active_host = [&adapter]() -> std::optional<mujoco::studio::ViewerUiContext::Host> {
			const auto kind = adapter.Viewers().ActiveKind();
			if (!kind) {
				return std::nullopt;
			}
			return *kind == ViewerKind::Web ? mujoco::studio::ViewerUiContext::Host::kWeb :
			                                  mujoco::studio::ViewerUiContext::Host::kNative;
		};
		config.web_ui.publish_active_view = [&publisher](const mujoco::studio::ViewerUiContext *active) {
			if (active == nullptr) {
				publisher->ClearActiveViewState();
			} else {
				publisher->SetActiveViewState(web::SnapshotActiveView(*active));
			}
		};
		config.web_ui.publish_frame = [&listener](std::vector<std::vector<std::byte>> messages, std::uint64_t frame_index,
		                                          std::uint64_t session_generation) {
			std::size_t bytes = 0;
			for (const auto &message : messages) {
				bytes += message.size();
			}
			CheckSendable(bytes, kMaxUiBatchBytes, "UI frame batch");
			listener->PublishUiFrame(std::move(messages), frame_index, session_generation);
		};
	}
	// Converted models of the two newest dropped URDFs: the loaded one and its replacement, so a replacement that
	// fails to load leaves the loaded model's file. Only the LaunchStudio thread touches them.
	TempFile dropped_temp;
	TempFile older_dropped_temp;
	if (listener) {
		// The listener keeps only files an Active browser UI uploaded.
		config.web_ui.take_dropped_model = [&]() -> std::string {
			return listener->TakeDroppedModel().value_or(std::string{});
		};
		// A URDF is converted here, on the LaunchStudio thread that loads it as the startup description is, and
		// only after the uploader's guard allowed the load.
		config.web_ui.prepare_dropped_model = [&](std::string uploaded) -> std::string {
			try {
				DroppedModelLoad dropped = PrepareDroppedModel(uploaded, options.bundle.value_or(DescriptionBundle{}));
				if (!dropped.temp_file.empty()) {
					if (!older_dropped_temp.path.empty()) {
						std::remove(older_dropped_temp.path.c_str());
					}
					older_dropped_temp.path = std::move(dropped_temp.path);
					dropped_temp.path       = dropped.temp_file;
				}
				return dropped.model_file;
			} catch (const std::exception &e) {
				// A bad upload must not end the server.
				backend.ControlLogError(std::string("Dropped model refused: ") + e.what());
				return {};
			}
		};
		config.web_ui.offer_download = [&](std::string filename, std::vector<std::byte> bytes) -> std::string {
			try {
				return listener->OfferDownload(std::move(filename), std::move(bytes));
			} catch (const std::exception &e) {
				backend.ControlLogError(std::string("Save model download refused: ") + e.what());
				return {};
			}
		};
	}
	std::exception_ptr web_error;
	config.on_app_quitting = [&] {
		adapter.CloseHandleAdmission();
		if (listener) {
			publisher->Stop();
			try {
				listener->Stop();
			} catch (...) {
				web_error = std::current_exception();
			}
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
	if (publisher) {
		publisher->ThrowIfFailed();
	}
	return rc;
}

bool IsHeadlessGfxMode(const std::string &gfx_mode)
{
	return mujoco::studio::IsHeadless(
	    mujoco::studio::GraphicsModeFromString(gfx_mode, mujoco::studio::GraphicsMode::FilamentOpenGl));
}

} // namespace mujoco_nexus::studio
