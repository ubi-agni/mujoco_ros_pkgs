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

#ifndef MUJOCO_STUDIO_LAUNCHER_H_
#define MUJOCO_STUDIO_LAUNCHER_H_

#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include <mujoco/mujoco.h>

#include "studio/sim/sim_control.h"
#include "studio/ux/mutation_guard.h"
#include "studio/ux/viewer_role.h"
#include "studio/ux/viewer_ui_context.h"

namespace mujoco::studio {

class WebUiPort;

// The Web viewer's camera as of one Web frame, with the input mapping its browser needs when it moves the camera.
struct WebCameraView
{
	const mjvCamera *camera = nullptr;
	// As in ux/interaction.h (kTumbleCameraIdx, kFreeCameraIdx, ...).
	int camera_index = 0;
	// The browser's mouse and keyboard move the camera: its 3D view has the focus and the host does not move the
	// camera itself. Both are false while the host moves it.
	bool mouse_focus    = false;
	bool keyboard_focus = false;
};

// The Studio UI of one Web viewer, drawn headless in the LaunchStudio loop right after each native frame, on the
// LaunchStudio thread. The callbacks run on that thread; exceptions from them, and from drawing the frame, end
// LaunchStudio with that exception.
struct WebUiConfig
{
	// Off: no WebUiPort is created and no callback is called. On: every callback must be set.
	bool enable = false;

	// The Web viewer's guard and role, like LauncherConfig::may_mutate and viewer_role. It has no Take control.
	MutationGuard may_mutate;
	ViewerRoleProvider viewer_role;

	// The port is valid from on_port_ready until on_port_closing returns. Both run while the App exists, after the
	// initial model loaded; on_port_closing also runs when the main loop ends with an exception.
	std::function<void(WebUiPort *)> on_port_ready;
	std::function<void()> on_port_closing;

	// Asked once per loop iteration after the Web frame. Only while it returns true are the port's messages taken;
	// non-empty batches go whole to publish_frame. A batch is a delta against the previous one, so none may be lost.
	std::function<bool()> window_open;
	std::function<void(std::vector<std::vector<std::byte>> messages, std::uint64_t frame_index,
	                   std::uint64_t session_generation)>
	    publish_frame;

	// Optional. Before each Web frame, with the Web viewer's own camera: adopts a camera its browser sent. Returns
	// whether the browser moves the camera itself now; the frame then does not move it from the mouse or keys.
	std::function<bool(mjvCamera &camera)> adopt_client_camera;

	// Optional. After each Web frame, the Web viewer's camera as the browser should see it. Null when no frame was
	// drawn (no holder, or its browser has sent no input yet). The view is valid for the call only.
	std::function<void(const WebCameraView *view)> publish_camera;

	// Optional, with publish_active_view. Which kind of viewer holds Active now; nullopt when the slot is vacant.
	std::function<std::optional<ViewerUiContext::Host>()> active_host;

	// Optional. Once per loop iteration after the Web frame, on the LaunchStudio thread: the Active viewer's context
	// (the native one, or the Web holder's), or null when vacant. Valid for the call only; it is read, never kept.
	std::function<void(const ViewerUiContext *active)> publish_active_view;

	// Optional. Asked once per loop iteration after the Web frame: the path of a model file the Web viewer uploaded,
	// once, or empty. It loads under the Web viewer's guard like any model load, so a viewer that is no longer
	// allowed to mutate loses it. Unset: dropped files are never loaded.
	std::function<std::string()> take_dropped_model;

	// Optional. Turns the uploaded path into the file to load (a URDF becomes a composed model), or returns empty to
	// refuse it. It runs only after the viewer's guard allowed the load, so a demoted viewer triggers no conversion.
	// A throw ends LaunchStudio, so the callback handles bad uploads itself. Unset: the uploaded path loads as is.
	std::function<std::string(std::string uploaded)> prepare_dropped_model;

	// Optional. Save model of an Active Web viewer: the host serves `bytes` as a download named `filename` and
	// returns the absolute URL the viewer's browser opens. Returns empty when it cannot. Runs on the LaunchStudio
	// thread. Unset: a Web viewer has no Save model.
	std::function<std::string(std::string filename, std::vector<std::byte> bytes)> offer_download;
};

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

	// False runs the host with no Filament renderer (no Vulkan or display driver needed): Studio only steps the
	// simulation and serves its viewers. Requires a headless gfx_mode; LaunchStudio throws std::invalid_argument
	// otherwise, so a visible UI is never silently demoted.
	bool render_backend = true;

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

	// Called once on the main thread after the main loop exits, also when it
	// ends with an exception, before the App is destroyed and the physics
	// thread is joined. The physics thread may still be running or blocked
	// inside a ModelPlugin callback: wake anything that can block it here.
	std::function<void()> on_app_quitting;

	// Polled once per main loop iteration on the thread running LaunchStudio.
	// Returning true quits like closing the window. Embedders that run Studio
	// on a worker thread stop it with this instead of a process signal.
	std::function<bool()> quit_requested;

	// Decides per call whether the viewer may mutate the shared simulation (perturb, model load/save, spec commit,
	// option write-back). Unset denies every viewer mutation (fail closed); a single-viewer embedder that wants
	// them must set an explicit guard such as AllowAllMutations().
	MutationGuard may_mutate;

	// Called once, right after the graphics mode settled (including an automatic offscreen fallback) and before the App
	// exists, with whether the native window will show a UI. False for a headless host: nobody can drive that UI, so
	// the embedder should not let it hold the Active slot.
	std::function<void(bool native_ui_visible)> on_native_ui_settled;

	// Shows this viewer's Active/Passive role and a Take control button. Both unset: no role bar. The UI only
	// reflects the host; may_mutate still decides.
	ViewerRoleProvider viewer_role;
	TakeControlRequest take_control;

	// Reload world: re-parse the world file and swap the compiled model in with the running dynamics. Both unset:
	// the action stays disabled. `reload_world_available` says a session exists; `reload_world` runs on the
	// LaunchStudio thread under the physics lock and must only hand off, because the swap is installed by this very
	// thread. The action is enabled for a viewer only while its may_mutate allows.
	// `report_error` may be called from any thread, also after the call returned: the UI thread shows the text in the
	// load-error banner, so a failure that never reaches the swap (world parse, compose) is visible on screen.
	std::function<bool()> reload_world_available;
	std::function<void(std::function<void(std::string)> report_error)> reload_world;

	// Spec for a model that was loaded without one (e.g. a composed .mjb): called on the UI thread under the physics
	// lock when SpecExplorer or SpecEditor first needs a spec while none is attached. Returns a spec describing the
	// loaded model that Studio then owns (mj_deleteSpec), or nullptr. A reason in `error` is shown as a load error;
	// nullptr with no reason means there is none to give. Studio does not ask again until the model changes. It asks
	// only for the model it loaded first and for Reload world swaps; any other model load ends the host's claim.
	// Unset: such a model stays without a spec.
	std::function<mjSpec *(std::string &error)> ensure_live_spec;

	WebUiConfig web_ui;

	// When false, SDL installs no SIGINT/SIGTERM handlers, so the embedding
	// process keeps its own signal handling and quits through quit_requested.
	bool handle_signals = true;

	// Host-requested MuJoCo engine threadpool size. Forwarded to App::Config::num_mj_threads.
	std::optional<int> num_mj_threads;
};

// Runs the MuJoCo Studio application.
// This function handles resource provider registration, graphics mode
// detection, app creation, and the main loop.
//
// Expects absl::ParseCommandLine to have been called before this.
int LaunchStudio(int argc, char **argv, LauncherConfig config = {});

} // namespace mujoco::studio

#endif // MUJOCO_STUDIO_LAUNCHER_H_
