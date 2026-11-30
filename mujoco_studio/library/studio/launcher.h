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

#ifndef MUJOCO_STUDIO_LAUNCHER_H_
#define MUJOCO_STUDIO_LAUNCHER_H_

#include <functional>
#include <string>

#include "studio/sim/sim_control.h"
#include "studio/ux/mutation_guard.h"
#include "studio/ux/viewer_role.h"

namespace mujoco::studio {

struct LauncherConfig
{
	// Title of the window.
	std::string title = "MuJoCo Studio";

	// Initial window width.
	int window_width = 1400;

	// Initial window height.
	int window_height = 720;

	// Model file to load on startup. If empty, the launcher will try to load
	// from flags or command line arguments.
	std::string model_file = "";

	std::string gfx_mode = "";

	// Optional verbose breadcrumb sink (empty: silent).
	std::function<void(const std::string &)> log_debug;

	// Called once right after the App is created, before the initial model is
	// loaded, so no step has run yet. The physics thread is already running:
	// only store the reference here and use it from ModelPlugin callbacks. The
	// SimControl stays valid until LaunchStudio returns.
	std::function<void(SimControl &)> on_app_created;

	// Called once after the App is created and the initial model is loaded,
	// before the main loop starts. The SimControl stays valid until LaunchStudio
	// returns. The physics thread is already running, so only store the
	// reference here and use it from ModelPlugin callbacks.
	std::function<void(SimControl &)> on_app_ready;

	// Called once on the main thread after the main loop exits, before the App
	// is destroyed and the physics thread is joined. The physics thread may
	// still be running or blocked inside a ModelPlugin callback: wake anything
	// that can block it here.
	std::function<void()> on_app_quitting;

	// Polled once per main loop iteration on the thread running LaunchStudio.
	// Returning true quits like closing the window. Embedders that run Studio
	// on a worker thread stop it with this instead of a process signal.
	std::function<bool()> quit_requested;

	// Decides per call whether the viewer may mutate the shared simulation (perturb, model load/save, spec commit,
	// option write-back). Unset denies every viewer mutation (fail closed); a single-viewer embedder that wants
	// them must set an explicit guard such as AllowAllMutations().
	MutationGuard may_mutate;

	// Shows this viewer's Active/Passive role and a Take control button. Both unset: no role bar. The UI only
	// reflects the host; may_mutate still decides.
	ViewerRoleProvider viewer_role;
	TakeControlRequest take_control;

	// When false, SDL installs no SIGINT/SIGTERM handlers, so the embedding
	// process keeps its own signal handling and quits through quit_requested.
	bool handle_signals = true;
};

// Runs the MuJoCo Studio application.
// This function handles resource provider registration, graphics mode
// detection, app creation, and the main loop.
//
// Expects absl::ParseCommandLine to have been called before this.
int LaunchStudio(int argc, char **argv, LauncherConfig config = {});

} // namespace mujoco::studio

#endif // MUJOCO_STUDIO_LAUNCHER_H_
