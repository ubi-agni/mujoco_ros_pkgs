#pragma once

#include <mujoco_nexus/studio/studio_server.hpp>

#include <map>
#include <optional>
#include <string>

namespace mujoco_nexus::studio {

/**
 * What a Simulation Server entrypoint reads from its own source (ROS parameters, DDS or bare-server arguments) before
 * the host starts. Entrypoints fill it; ToStudioServerOptions is the one place that turns it into StudioServerOptions,
 * so every flavor starts the host the same way.
 */
struct StartupSettings
{
	/// Explicit Studio graphics mode; empty derives it from `headless`.
	std::string gfx_mode;
	/// No window and no display server. Picks the software Vulkan mode unless `gfx_mode` is set.
	bool headless = false;
	/// Camera planes are published, so a headless host still needs a renderer for them.
	bool camera_planes = false;
	std::string modelfile;
	/// Description bundle parameters in the parser's dotted form (`urdf.path`, `description.base_mode`, ...).
	std::map<std::string, std::string> bundle;
	/// False starts paused.
	bool unpause         = false;
	bool eval_mode       = false;
	bool sim_time_rewind = false;
	std::optional<web::WebViewerOptions> web_viewer;
	bool allow_web_active = true;
	std::optional<int> num_mj_threads;
};

/// The graphics mode Studio is started with: `gfx_mode`, else software Vulkan for a headless host, else Studio's
/// default.
std::string ResolveGfxMode(const StartupSettings &settings);

/**
 * Builds the options for RunStudioServer. The ports (`config_source`, `time_publisher`) and flavor-specific hooks are
 * left to the caller; `on_ready` and `on_quitting` stay empty, so a caller sets its own or chains it
 * with ChainOnReady and ChainOnQuitting.
 */
StudioServerOptions ToStudioServerOptions(const StartupSettings &settings, const std::string &admin_hash);

/// Runs `next` after any hook already set, so a flavor adds its own without dropping the settings' hooks.
void ChainOnReady(StudioServerOptions &options, std::function<void(StudioServerHandle &)> next);
/// Runs `next` before any hook already set.
void ChainOnQuitting(StudioServerOptions &options, std::function<void()> next);

} // namespace mujoco_nexus::studio
