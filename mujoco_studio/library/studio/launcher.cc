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
// Changed by us (David P. Leins): embedder callbacks, quit request and signal handling.

#include "studio/launcher.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <string_view>

#include <SDL_hints.h>
#include <mujoco/mujoco.h>
#include "studio/hal/graphics_mode.h"
#include "studio/io/resources.h"
#include "studio/ux/gui.h"
#include "studio/app.h"

namespace mujoco::studio {

int LaunchStudio(int argc, char **argv, LauncherConfig config)
{
	const std::string ini_path = GetDefaultIniPath();

	if (!config.handle_signals) {
		SDL_SetHint(SDL_HINT_NO_SIGNAL_HANDLERS, "1");
	}

	mujoco::studio::RegisterProviders();

	auto gfx_mode = GraphicsModeFromString(config.gfx_mode, GraphicsMode::FilamentOpenGl);
	// Offscreen rendering can still present frames to a visible SDL window. Compute hide_window before any
	// Wayland/:20 auto-offscreen fallback so that fallback keeps the window visible (hide_window=false).
	const bool hide_window      = IsHeadless(gfx_mode);
	bool fallback               = false;
	const char *display         = std::getenv("DISPLAY");
	const char *session_type    = std::getenv("XDG_SESSION_TYPE");
	const char *wayland_display = std::getenv("WAYLAND_DISPLAY");
	const bool wayland          = (session_type && std::string_view(session_type) == "wayland") || wayland_display;
	if (config.gfx_mode.empty() && (wayland || (display && strcmp(display, ":20") == 0))) {
		gfx_mode = GraphicsMode::FilamentOpenGlHeadless;
		fallback = true;
	} else if (wayland && gfx_mode == GraphicsMode::FilamentOpenGl) {
		mju_error("Wayland does not support '%s' graphics mode. "
		          "Restart with a different graphics mode, or login using X11.",
		          config.gfx_mode.c_str());
	}
	if (config.log_debug) {
		config.log_debug("Studio launch: gfx_mode=" + std::string(GraphicsModeToString(gfx_mode)) +
		                 ", hide_window=" + (hide_window ? "true" : "false") + (fallback ? " (auto offscreen)" : ""));
	}

	// Use config values if they are set (non-default), otherwise use flags.
	mujoco::studio::App app({
	    .width        = config.window_width,
	    .height       = config.window_height,
	    .ini_path     = ini_path,
	    .gfx_mode     = gfx_mode,
	    .hide_window  = hide_window,
	    .title        = config.title,
	    .may_mutate   = std::move(config.may_mutate),
	    .viewer_role  = std::move(config.viewer_role),
	    .take_control = std::move(config.take_control),
	    .log_debug    = config.log_debug,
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

	if (config.on_app_ready) {
		config.on_app_ready(app.sim_control());
	}

	while (app.Update()) {
		if (config.quit_requested && config.quit_requested()) {
			break;
		}
		app.BuildGui();
		app.Render();
	}
	if (config.on_app_quitting) {
		config.on_app_quitting();
	}
	return 0;
}

} // namespace mujoco::studio
