// Copyright 2026 DeepMind Technologies Limited
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
//
// Changed by us (David P. Leins): embedder callbacks, quit request and signal handling; the Web viewer's headless
// UI frame and its camera hand-off.

#include "studio/launcher.h"

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>

#include <SDL_hints.h>
#include <mujoco/mujoco.h>
#include "studio/hal/graphics_mode.h"
#include "studio/io/resources.h"
#include "studio/ux/gui.h"
#include "studio/ux/viewer_ui_context.h"
#include "studio/web/web_ui_port.h"
#include "studio/app.h"

namespace mujoco::studio {

int LaunchStudio(int argc, char **argv, LauncherConfig config)
{
	const std::string ini_path = GetDefaultIniPath();

	if (!config.handle_signals) {
		SDL_SetHint(SDL_HINT_NO_SIGNAL_HANDLERS, "1");
	}

	mujoco::studio::RegisterProviders();

	auto gfx_mode               = GraphicsModeFromString(config.gfx_mode, GraphicsMode::FilamentOpenGl);
	bool fallback               = false;
	const char *display         = std::getenv("DISPLAY");
	const char *session_type    = std::getenv("XDG_SESSION_TYPE");
	const char *wayland_display = std::getenv("WAYLAND_DISPLAY");
	const bool wayland          = (session_type && std::string_view(session_type) == "wayland") || wayland_display;
	if (config.gfx_mode.empty() && (wayland || (display && strcmp(display, ":20") == 0))) {
		gfx_mode = GraphicsMode::FilamentVulkanSoftware;
		fallback = true;
	} else if (wayland && gfx_mode == GraphicsMode::FilamentOpenGl) {
		mju_error("Wayland does not support '%s' graphics mode. "
		          "Restart with a different graphics mode, or login using X11.",
		          config.gfx_mode.c_str());
	}
	// Headless never shows a UI (including auto-fallback). hide_window follows the final gfx mode.
	const bool hide_window = IsHeadless(gfx_mode);
	if (!config.render_backend && !hide_window) {
		throw std::invalid_argument("LaunchStudio: render_backend=false needs a headless gfx mode, got '" +
		                            std::string(GraphicsModeToString(gfx_mode)) + "'");
	}
	if (config.log_debug) {
		config.log_debug("Studio launch: gfx_mode=" + std::string(GraphicsModeToString(gfx_mode)) +
		                 ", hide_window=" + (hide_window ? "true" : "false") + (fallback ? " (auto offscreen)" : ""));
	}

	if (config.on_native_ui_settled) {
		config.on_native_ui_settled(!hide_window);
	}

	// Use config values if they are set (non-default), otherwise use flags.
	mujoco::studio::App app({
	    .width                  = config.window_width,
	    .height                 = config.window_height,
	    .ini_path               = ini_path,
	    .gfx_mode               = gfx_mode,
	    .hide_window            = hide_window,
	    .render_backend         = config.render_backend,
	    .title                  = config.title,
	    .may_mutate             = std::move(config.may_mutate),
	    .viewer_role            = std::move(config.viewer_role),
	    .take_control           = std::move(config.take_control),
	    .reload_world_available = std::move(config.reload_world_available),
	    .reload_world           = std::move(config.reload_world),
	    .ensure_live_spec       = std::move(config.ensure_live_spec),
	    .web_offer_download     = config.web_ui.enable ? config.web_ui.offer_download : nullptr,
	    .log_debug              = config.log_debug,
	    .num_mj_threads         = config.num_mj_threads,
	});

	if (config.on_app_created) {
		config.on_app_created(app.sim_control());
	}

	if (config.model_file.empty()) {
		app.InitEmptyModel();
	} else {
		app.LoadModelFromFile(config.model_file);
		if (app.load_failed()) {
			std::fprintf(stderr, "Failed to load model '%s': %s\n", config.model_file.c_str(), app.load_error().c_str());
			return 1;
		}
	}

	const WebUiConfig &web = config.web_ui;
	if (web.enable && !(web.on_port_ready && web.on_port_closing && web.window_open && web.publish_frame)) {
		throw std::invalid_argument("LaunchStudio: web_ui is enabled without all of its callbacks");
	}
	// Destroyed before the App, which owns the native Dear ImGui context the port restores.
	std::unique_ptr<WebUiPort> web_port;
	std::unique_ptr<ViewerUiContext> web_ctx;
	std::uint64_t web_ctx_session = 0;

	std::exception_ptr error;
	try {
		if (web.enable) {
			web_port = std::make_unique<WebUiPort>();
			web.on_port_ready(web_port.get());
		}
		if (config.on_app_ready) {
			config.on_app_ready(app.sim_control());
		}

		while (app.Update()) {
			if (config.quit_requested && config.quit_requested()) {
				break;
			}
			app.BuildGui();
			app.Render();
			if (!web_port) {
				continue;
			}
			// Here, not in a plugin or UI hook: those run under the physics lock BuildWebFrame takes, and Dear
			// ImGui's current context is a global only this thread may switch.
			bool drew = false;
			web_port->DriveFrame([&] {
				const std::uint64_t session = web_port->SessionGeneration();
				if (!web_ctx || session != web_ctx_session) {
					// The physics thread must not hold the context that is about to be destroyed. The native context stands
					// in until this iteration publishes: its own guard still decides, so a Web holder applies nothing
					// meanwhile.
					app.SetActivePerturbContext(&app.native_ui_context());
					// A new holder starts from a fresh UI state, never the previous holder's.
					web_ctx = std::make_unique<ViewerUiContext>(ViewerUiContext::Host::kWeb, web.may_mutate, web.viewer_role,
					                                            TakeControlRequest{});
					web_ctx_session = session;
				}
				if (web.adopt_client_camera) {
					web_ctx->client_moves_camera = web.adopt_client_camera(*web_ctx->camera);
				}
				app.BuildWebFrame(*web_ctx);
				drew = true;
				if (web.publish_camera) {
					// Read while the holder's Dear ImGui context is current: its focus decides who may move the camera.
					const CameraInput input = ReadImGuiCameraInput();
					const bool client       = web_ctx->client_moves_camera;
					const WebCameraView view{ web_ctx->camera, web_ctx->camera_idx, client && input.mouse_focus,
						                       client && input.keyboard_focus };
					web.publish_camera(&view);
				}
			});
			if (web.publish_camera && !drew) {
				web.publish_camera(nullptr);
			}
			if (web.active_host || web.publish_active_view) {
				const auto host = web.active_host ? web.active_host() : std::nullopt;
				// A Web context belongs to the session that drew it. After a holder change it is stale until the new
				// holder's first frame replaces it: resolve it as absent, so its armed perturb and options never act
				// under the new holder's lease.
				ViewerUiContext *current_web =
				    web_ctx && web_ctx_session == web_port->SessionGeneration() ? web_ctx.get() : nullptr;
				ViewerUiContext *active = ResolveActiveContext(host, app.native_ui_context(), current_web);
				// Physics applies the perturb of the same viewer the Web state follows. Without an active_host the
				// native viewer stays the source.
				if (web.active_host) {
					app.SetActivePerturbContext(active);
				}
				if (web.publish_active_view) {
					web.publish_active_view(active);
				}
			}
			if (!app.NativeUiContextsCurrent()) {
				throw std::logic_error("LaunchStudio: the Web UI frame left another Dear ImGui context current");
			}
			// A drop comes from the holder's page, which has drawn a frame by then, so its context exists. One that
			// arrives first waits in the callback's queue.
			if (web.take_dropped_model && web_ctx) {
				if (std::string dropped = web.take_dropped_model(); !dropped.empty()) {
					app.RequestDroppedModelLoad(*web_ctx, std::move(dropped), web.prepare_dropped_model);
				}
			}
			if (web.window_open()) {
				UiFrameBatch batch = web_port->TakeMessages();
				if (!batch.messages.empty()) {
					web.publish_frame(std::move(batch.messages), batch.frame_index, batch.session_generation);
				}
			}
		}
	} catch (...) {
		error = std::current_exception();
	}
	// The physics thread outlives web_ctx, so it must stop reading it before it is destroyed.
	app.SetActivePerturbContext(nullptr);
	// The first error wins; teardown still runs so the port is detached before it is destroyed and the physics
	// thread is woken before the App joins it.
	if (web_port) {
		try {
			web.on_port_closing();
		} catch (...) {
			if (!error) {
				error = std::current_exception();
			}
		}
		web_port.reset();
	}
	if (config.on_app_quitting) {
		try {
			config.on_app_quitting();
		} catch (...) {
			if (!error) {
				error = std::current_exception();
			}
		}
	}
	if (error) {
		std::rethrow_exception(error);
	}
	return 0;
}

} // namespace mujoco::studio
