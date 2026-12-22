#pragma once

#include <mujoco_nexus/description_bundle.hpp>
#include <mujoco_nexus/middleware/i_config_source.hpp>
#include <mujoco_nexus/middleware/i_time_publisher.hpp>
#include <mujoco_nexus/plugin_adapter.hpp>
#include <mujoco_nexus/runtime_options.hpp>
#include <mujoco_nexus/studio/initial_load.hpp>
#include <mujoco_nexus/studio/web/web_viewer_listener.hpp>

#include <mujoco/mujoco.h>

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>

namespace mujoco_nexus {
namespace middleware {
class MiddlewareCore;
} // namespace middleware
namespace rendering {
class OffscreenHost;
} // namespace rendering
} // namespace mujoco_nexus

namespace mujoco_nexus::studio {

class StudioControlBackend;

/// Builds the server's plugin factory from what its ServerContext needs. Called once, before Studio starts.
using PluginFactoryBuilder = std::function<std::unique_ptr<IPluginAdapterFactory>(middleware::MiddlewareCore &core,
                                                                                  rendering::OffscreenHost &offscreen)>;

/// What an embedding process may drive while the server runs. Valid from StudioServerOptions::on_ready until
/// StudioServerOptions::on_quitting returns.
class StudioServerHandle
{
public:
	/// `web_viewer` is null when the web viewer is disabled.
	StudioServerHandle(middleware::MiddlewareCore &core, StudioControlBackend &backend,
	                   const web::WebViewerListener *web_viewer)
	    : core_(core), backend_(backend), web_viewer_(web_viewer)
	{
	}
	middleware::MiddlewareCore &core() const { return core_; }
	/// The port the web viewer listens on; 0 when it is disabled.
	int WebViewerPort() const { return web_viewer_ != nullptr ? web_viewer_->Port() : 0; }
	/// Studio's own speed setting, which the Core does not cover. The factor is applied as given: above 1 runs faster
	/// than real time, 0.0 is unbound (as fast as the per-frame CPU budget allows). Throws std::invalid_argument for a
	/// negative, non-finite or below-minimum (0.001) factor, std::runtime_error when Studio's physics thread does not
	/// apply it in time.
	void SetRealTimeFactor(double rt_factor);
	double RealTimeFactor() const;
	/// Runs `body` on the physics thread with the live model and data of the current Model Generation; they must not
	/// escape it. Throws std::runtime_error when no model is bound or the physics thread does not run in time.
	void WithBorrowedModel(const std::function<void(const mjModel *, const mjData *)> &body) const;
	/// Parks Studio's physics thread inside `body`, which runs on it: nothing steps and no model is swapped until it
	/// returns. `body` may call WithBorrowedModel and EditLive directly. Throws std::runtime_error when the physics
	/// thread does not start `body` in time (it is then never run); once started there is no time limit.
	void HoldPhysics(const std::function<void()> &body) const;
	/// Physics thread only (inside HoldPhysics): `body` may write the live model and data of the current Model
	/// Generation. `edits_model` marks model values as edited so the next recompile keeps them.
	void EditLive(const std::function<void(mjModel *, mjData *)> &body, bool edits_model) const;
	/// Runs `apply` once on the physics thread with the live model and data, without holding physics afterwards.
	/// Throws std::runtime_error when the physics thread does not start it in time (it is then never run).
	void ApplyDataEdits(const std::function<void(mjModel *, mjData *)> &apply) const;
	/// Model Generation of the live model; changes on every load, reload, recompile and attach.
	std::uint64_t ModelGeneration() const;

private:
	middleware::MiddlewareCore &core_;
	StudioControlBackend &backend_;
	const web::WebViewerListener *web_viewer_;
};

struct StudioServerOptions
{
	/// Studio graphics mode; empty selects Studio's default.
	std::string gfx_mode;
	/// False starts a headless host with no Filament renderer: no Vulkan or display driver is needed and no frame is
	/// drawn, so only physics, the Control API and web viewers run. Needs a headless `gfx_mode`; Studio refuses to
	/// start otherwise. True (default) creates the renderer.
	bool render_backend = true;
	/// Initial load inputs, resolved by ResolveInitialLoad unless `resolve_initial_load` is set.
	std::string modelfile;
	std::optional<DescriptionBundle> bundle;
	/// Resolves `package://` mesh URIs of the startup description and of models dropped into a browser. Only the ROS
	/// flavors set it; unset refuses such URIs.
	PackageResolver package_resolver;
	/// Replaces ResolveInitialLoad, which reads file sources only. A flavor sets it to read topic sources too; it
	/// runs on the RunStudioServer thread before Studio starts, and a throw fails the initial load like any other.
	std::function<InitialLoad()> resolve_initial_load;
	/// Pause state applied before Studio's first step; unset keeps Studio's own choice.
	std::optional<bool> start_paused;
	bool eval_mode = false;
	std::string admin_hash;
	/// Sim time rewind (middleware::SimTimePolicy). Disabled keeps /clock monotonic; enabled lets /clock follow the
	/// state backwards on reload and history scrub. Logged at every start.
	bool sim_time_rewind = false;
	/// Flavor ports; both must outlive the call.
	middleware::IConfigSource *config_source   = nullptr;
	middleware::ITimePublisher *time_publisher = nullptr;
	/// Unset: the server runs no plugins. Studio has stopped stepping when the plugins are destroyed; the factory
	/// outlives them and is destroyed before the offscreen host.
	PluginFactoryBuilder plugin_factory;
	/// Prefix of the server's own log lines.
	std::string log_prefix = "[mujoco_server]";
	/// Optional verbose breadcrumb sink (empty: silent). Wired to MJR_DEBUG by the ROS server.
	std::function<void(const std::string &)> log_debug;
	/// Startup Runtime Options patch, applied to the initial model before its first step.
	std::optional<RuntimeOptionsPatch> runtime_options;
	/// The browser viewer. Unset or not enabled: nothing is bound, probed or drawn for it. Enabled: a listener start
	/// failure fails the server start, and once serving, a web viewer error ends the server with that exception.
	std::optional<web::WebViewerOptions> web_viewer;
	/// Whether a browser UI may hold the Active role (default). A headless host, or one with a hidden window, leaves
	/// the Active slot to the first browser UI claim; false keeps every browser Passive.
	bool allow_web_active = true;
	/// MuJoCo engine threadpool size (`num_mj_threads` / launch `mujoco_threads`). Unset: Studio keeps its ini /
	/// default. Set: applied after Studio loads settings (capped; values below 2 stay single-threaded).
	std::optional<int> num_mj_threads;

	// Embedding: the server runs inside a larger process, e.g. on a worker thread of a Python interpreter. Studio's
	// main thread is the thread that calls RunStudioServer; all three hooks run on it.
	/// Polled every Studio frame once ready; true quits Studio like closing its window.
	std::function<bool()> quit_requested;
	/// Once the initial model is loaded. Not called when the initial load fails.
	std::function<void(StudioServerHandle &)> on_ready;
	/// After Studio's main loop exited, before the handle becomes invalid. Called only after on_ready.
	std::function<void()> on_quitting;
	/// False leaves SIGINT/SIGTERM to the embedding process; it stops Studio through quit_requested.
	bool handle_signals = true;
};

/**
 * Runs a Simulation Server: Studio owns model, data and stepping, and the Simulation Middleware Core is attached
 * through the Studio adapter. Blocks until Studio quits (window closed, quit_requested, or SIGINT/SIGTERM while
 * handle_signals is set). Only one server may run per process at a time; sequential servers are fine.
 *
 * Prints "<log_prefix> ready" once the initial model is loaded. A paused start also publishes sim time 0 then.
 * Returns non-zero, without "ready", when the initial load fails; nothing falls back to an empty scene.
 */
int RunStudioServer(const StudioServerOptions &options);

/// True when `gfx_mode` names a windowless Studio mode (`vulkan_software` and its `opengl_headless` / `opengl_software`
/// aliases). A flavor with no camera planes uses it to set `render_backend = false`: headless without offscreen
/// cameras needs no renderer.
bool IsHeadlessGfxMode(const std::string &gfx_mode);

} // namespace mujoco_nexus::studio
