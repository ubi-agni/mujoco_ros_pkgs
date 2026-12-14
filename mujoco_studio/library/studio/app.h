// Copyright 2025 DeepMind Technologies Limited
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
// Changed by us (David P. Leins): SimControl port, load-failure flag, ModelPlugin post_reset; per-viewer UI contexts,
// guarded viewer actions and the Web UI frame; embedder reset, reload and model load hooks.

#ifndef MUJOCO_STUDIO_APP_H_
#define MUJOCO_STUDIO_APP_H_

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <thread>
#include <unordered_map>
#include <utility>
#include <variant>
#include <vector>

#include <mujoco/mujoco.h>
#include "render/filament/support/imgui_bridge.h"
#include "render/filament/support/renderer.h"
#include "studio/hal/graphics_mode.h"
#include "studio/hal/window.h"
#include "studio/render/model_scene.h"
#include "studio/sim/model_holder.h"
#include "studio/sim/sim_history.h"
#include "studio/sim/sim_control.h"
#include "studio/sim/sim_profiler.h"
#include "studio/sim/step_control.h"
#include "studio/ux/camera_control.h"
#include "studio/ux/gui.h"
#include "studio/ux/imgui_widgets.h"
#include "studio/ux/interaction.h"
#include "studio/ux/picture_gui.h"
#include "studio/ux/spec_editor.h"
#include "studio/ux/viewer_role.h"
#include "studio/ux/viewer_ui_context.h"

struct ImPlotContext;

namespace mujoco::studio {

struct AppTestPeer;

// Owns, updates, and renders a MuJoCo simulation.
class App
{
public:
	// Configuration/initialization options for the application.
	struct Config
	{
		// The original width and height of the window.
		int width  = 0;
		int height = 0;

		// The path to the ini file containing the user settings.
		std::string ini_path;

		// The graphics configuration used for initializing the window.
		GraphicsMode gfx_mode = GraphicsMode::FilamentVulkan;
		bool hide_window      = false;

		// False creates no Filament renderer, so no Vulkan or display driver is needed; only valid with a headless
		// gfx_mode. Render, RenderToTexture and the scene stay inert, and the host only steps the simulation.
		bool render_backend = true;

		// The initial GUI theme. If set, overrides the default (kLight).
		std::optional<GuiTheme> initial_theme;

		// The application title shown in the window title bar.
		std::string title = "MuJoCo Studio";

		// See LauncherConfig::may_mutate. Unset denies every viewer mutation.
		MutationGuard may_mutate;

		// See LauncherConfig::viewer_role / take_control.
		ViewerRoleProvider viewer_role;
		TakeControlRequest take_control;

		// See LauncherConfig::reload_world. Both unset: Reload world stays disabled.
		std::function<bool()> reload_world_available;
		std::function<void(std::function<void(std::string)>)> reload_world;

		// See LauncherConfig::ensure_live_spec. Unset: a model without a spec keeps none.
		std::function<mjSpec *(std::string &error)> ensure_live_spec;

		// See WebUiConfig::offer_download. Unset: a Web viewer has no Save model.
		std::function<std::string(std::string filename, std::vector<std::byte> bytes)> web_offer_download;

		// Optional verbose breadcrumb sink (empty: silent).
		std::function<void(const std::string &)> log_debug;

		// Host-requested MuJoCo engine threadpool size. Applied after LoadSettings so it overrides ini `nthread`.
		// Unset: keep Studio's default / ini. Values below 2 run single-threaded (nthread 0).
		std::optional<int> num_mj_threads;
	};

	explicit App(Config config);
	~App();

	// Loads an empty mjModel.
	void InitEmptyModel();

	// Loads an mjModel from the given file. This extension should be one of:
	// .xml, .mjb, or .mjz.
	void LoadModelFromFile(const std::string &filepath);

	// Loads an mjModel from the given memory buffer. The content_type should be
	// one of: "text/xml", "application/mjb", or "application/mjz". For zip files,
	// a name is required in order to uniquely identify the model within the
	// archive.
	void LoadModelFromBuffer(std::span<const std::byte> buffer, std::string_view content_type, std::string_view name);

	// Selects and loads a keyframe by name or numerical index. If invalid,
	// silently ignores it.
	void LoadKeyframe(std::string_view keyframe);

	// Processes window events and advances the state of the simulation.
	bool Update();

	// Builds the GUI. We do this after Sync() to ensure we have the latest data
	// for building the GUI.
	void BuildGui();

	// Applies one Web viewer's input and builds its UI. Call inside
	// WebUiPort::DriveFrame, which makes the port's contexts current; throws
	// std::logic_error when the native contexts are current or `ctx` is not a
	// Web context. Native-host features (Picture-in-Picture, graphics mode, file
	// dialogs, screenshot, print, config files) are never shown. The Filament scene
	// editor, GuiPlugin windows and the SpecEditor are drawn only while the context
	// is an Active Web viewer (role Active and guard allowing), through the same
	// code as the native viewer; a Passive Web context never gets them.
	void BuildWebFrame(ViewerUiContext &ctx);

	// Renders everything (e.g. the simulation and the GUI).
	void Render();

	// True when this App's Dear ImGui and ImPlot contexts are the current ones.
	bool NativeUiContextsCurrent() const;

	// Height of the content the native viewer submitted to the named window on its last frame; 0 when the window is
	// absent or empty. Dear ImGui is private to the library, so tests read window content through this.
	float NativeWindowContentHeight(const char *name) const;

	// Same for the Dear ImGui context that is current right now; call it inside WebUiPort::DriveFrame, after
	// BuildWebFrame, to see what a Web viewer's last frame submitted.
	float CurrentWindowContentHeight(const char *name) const;

	// The native window's UI context. It reads and writes the camera, perturb,
	// visualization options and render flags the physics step and the host
	// renderer use.
	ViewerUiContext &native_ui_context() { return native_ui_context_; }

	// Whose perturbation the physics step applies: the Active viewer's context (native or Web), or null while the
	// slot is vacant (nothing is applied and the native perturbation is dropped). Until a host publishes one, the
	// native context applies, which is right for a host without Web viewers. Takes the physics lock; the context
	// must be unpublished (null) before it is destroyed. The step still asks that context's live guard each
	// time, so a viewer that lost Active between two publications applies nothing.
	void SetActivePerturbContext(ViewerUiContext *ctx);

	// Pause, speed, and single-step controls shared with the GUI.
	SimControl &sim_control() { return sim_control_; }

	// True when the most recent file or buffer load failed and Studio fell back
	// to an empty model.
	bool load_failed() const { return load_failed_; }
	const std::string &load_error() const { return load_error_; }

	enum FileDialog
	{
		FileDialog_None,
		FileDialog_Load,
		FileDialog_SaveXml,
		FileDialog_SaveMjb,
		FileDialog_PrintModel,
		FileDialog_PrintData,
		FileDialog_SaveScreenshot,
		NumFileDialogs,
	};

	enum class ModelFormat
	{
		kXml,
		kMjb,
	};

	// Viewer actions. Each one is the only path to its action: menu items,
	// shortcuts, widgets and window events all call it with the acting viewer's
	// context. It asks that context's guard right before acting and returns
	// false, changing nothing, when refused. Actions on host files or the native
	// window also refuse every non-native context. Call on the LaunchStudio
	// thread while the physics lock is held, as the UI build and the input
	// handlers do.
	//
	// Unloads the model at the next update.
	bool RequestUnload(ViewerUiContext &ctx);
	// Ends the main loop of the host process.
	bool RequestQuit(ViewerUiContext &ctx);
	// The native window's close button; a refused request is dropped.
	bool RequestWindowClose(ViewerUiContext &ctx);
	bool SetThreadCount(ViewerUiContext &ctx, int nthread);
	// Selects a keyframe (-1: none) and resets the simulation to it.
	bool SelectKeyframe(ViewerUiContext &ctx, int key);
	// Opens a host file dialog; physics pauses while it is open.
	bool OpenFileDialog(ViewerUiContext &ctx, FileDialog kind);
	// Writes, resets or (when Dear ImGui asks) automatically writes the
	// settings file.
	bool SaveConfig(ViewerUiContext &ctx);
	bool ResetConfig(ViewerUiContext &ctx);
	bool MaybeSaveSettings(ViewerUiContext &ctx);
	// Loads (dropped file, file dialog) or reloads the model at the next update.
	bool RequestModelLoad(ViewerUiContext &ctx, std::string model_file);
	bool RequestModelReload(ViewerUiContext &ctx);
	// Hands the host's world-only reload off (it blocks until Studio installs the model, so it must not run here).
	// Refused unless the context's guard allows and the host reports a reload session.
	bool RequestReloadWorld(ViewerUiContext &ctx);
	bool ReloadWorldAvailable() const;
	bool SaveModel(ViewerUiContext &ctx, const std::string &path, ModelFormat format);
	// Save model for an Active Web viewer: serializes the loaded model in `format`, hands the bytes to the host's
	// download sink and returns the URL its browser opens to save them; empty, with nothing offered, when refused
	// (not an Active Web viewer, no model, no sink, or the model cannot be written in that format). Never opens a
	// host file dialog or writes a file the host user chose. A model loaded from a compiled file (.mjb) can only be
	// saved as .mjb: XML needs the source MJCF.
	std::string OfferModelDownload(ViewerUiContext &ctx, ModelFormat format);
	// OfferModelDownload and tell the viewer's browser to open the URL. Call while the viewer's Dear ImGui context
	// is current (inside its frame).
	bool RequestModelDownload(ViewerUiContext &ctx, ModelFormat format);
	// Loads a model file a Web viewer dropped at the next update, under the same guard as any model load. `prepare`
	// (optional) turns the uploaded path into the file to load and runs only once the guard allows the load; an empty
	// result refuses the drop. Takes the physics lock itself, so it may run between frames on the LaunchStudio
	// thread. Throws std::logic_error for the native context, which has its own drop handling.
	bool RequestDroppedModelLoad(ViewerUiContext &ctx, std::string model_file,
	                             const std::function<std::string(std::string)> &prepare = nullptr);
	// Compiles the SpecEditor's spec into the model at the next update.
	bool RequestRecompile(ViewerUiContext &ctx);
	// Advances the paused simulation by one physics step.
	bool RequestSingleStep(ViewerUiContext &ctx);

private:
	friend struct AppTestPeer;
	// The kind of model that is currently loaded.
	enum ModelKind
	{
		kEmptyModel,
		kModelFromFile,
		kModelFromBuffer,
	};

	// Information for building a new empty model.
	struct EmptyModel
	{};

	// Information needed for building a model from a file.
	struct FileModel
	{
		std::string_view filepath;
	};

	// Information needed for building a model from a memory buffer.
	struct BufferModel
	{
		std::span<const std::byte> buffer;
		std::string_view content_type;
		std::string_view name;
	};

	// Information needed for recompiling the model.
	struct RecompileModel
	{};

	// Information needed for recompiling the model from the spec editor.
	struct RecompileFromSpec
	{};

	// Information needed for replacing the model by a compiled .mjb buffer while keeping the running dynamics.
	struct SwapModelKeepingState
	{
		std::span<const std::byte> buffer;
	};

	// Information needed for replacing the model by one compiled from a spec that adds or removes objects, keeping the
	// running dynamics of the joints and actuators both models have, matched by name. Owns `spec` from the moment the
	// build starts, whether or not it succeeds. `removed_bodies` names bodies of the running model that `spec` deletes
	// with their subtrees: the joints and actuators that belong to them may have no counterpart.
	struct SwapSpecMigratingState
	{
		mjSpec *spec;
		std::vector<std::string> removed_bodies = {};
	};

	// The different ways in which the model can be built.
	using BuildModelInfo = std::variant<EmptyModel, FileModel, BufferModel, RecompileModel, RecompileFromSpec,
	                                    SwapModelKeepingState, SwapSpecMigratingState>;

	using SpecPropertiesMode = ViewerUiContext::SpecPropertiesMode;

	// UI state that is persisted across application runs
	struct UiState
	{
		GuiTheme theme    = GuiTheme::kDark;
		float font_scale  = 1.0f;
		int window_width  = 0;
		int window_height = 0;
		int nthread       = 0;

		using Dict = std::unordered_map<std::string, std::string>;
		Dict ToDict() const;
		void FromDict(const Dict &dict);
	};

	// UI state that is transient and only needed while the application runs. Per-viewer UI state lives in
	// ViewerUiContext; what is left here is shared simulation state or belongs to the native window.
	struct UiTempState
	{
		bool should_exit       = false;
		bool update_threadpool = false;

		// Native window only.
		bool picture_in_picture = false;

		int key_idx = -1;

		// Controls. Index 0 is Inf; default is realtime.
		int speed_index = kPercentRealTimeRealtimeIndex;

		// Picture-in-Picture.
		std::vector<PipState> pips;

		// File dialogs.
		using enum FileDialog;
		FileDialog file_dialog = FileDialog_None;
		std::string last_path[NumFileDialogs];
		char filename[1000] = "";
	};

	// (Re)builds the model based on the given configuration.
	// Returns false only when an in-place recompile failed and the prior model was kept.
	bool BuildModel(const BuildModelInfo &info);

	// Updates the currently loaded model to the given model. If model is null,
	// then compile the spec to a model.
	void OnModelLoaded(std::string_view filename, ModelKind model_kind);

	// Populates the scene with the recently loaded model.
	void InitModelScene();

	// Returns the Renderer::View for the main simulation.
	Renderer::View GetSceneView();

	// Returns the Renderer::View for the UX.
	Renderer::View GetUxView();

	struct KeyframeSelection
	{
		bool is_reload = false;
		int key_idx    = -1;
		std::string key_name;
		std::vector<std::string> all_old_names;
	};
	KeyframeSelection CaptureKeyframeSelection(bool is_reload) const;
	void RestoreKeyframeSelection(const KeyframeSelection &saved);
	// Resets the model-dependent UI and scene state after an in-place model swap (no physics reset).
	void RefreshAfterModelSwap(const KeyframeSelection &saved_key);

	void SwitchGraphicsMode(int width, int height, GraphicsMode mode);

	void SetLoadError(std::string error);
	void RecordLoadError(std::string_view error);
	void UpdateFilePaths(const std::string &resolved_path);

	void ResetPhysics(bool notify_plugins = true);
	// Viewer-initiated reset; gated, denied is a no-op. Returns whether it ran.
	bool ViewerReset(ViewerUiContext &ctx);
	void UpdatePhysics();
	void PreStep(const mjModel *m, mjData *d);
	void PostStep(const mjModel *m, mjData *d);

	void LoadSettings();
	void SaveSettings();
	void ApplyWindowStateStorage();

	void LoadHistory(ViewerUiContext &ctx, int offset);
	// Loads the frame selected in the timeline GUI if it differs from the frame
	// the history buffer is currently at. Call after rendering a scrubber.
	void ApplyTimelineScrub(ViewerUiContext &ctx);

	void SetSpeedIndex(int idx);

	static bool IsNative(const ViewerUiContext &ctx) { return ctx.host == ViewerUiContext::Host::kNative; }
	// A Web context whose viewer holds Active right now: its role says so and the host guard allows. Asked fresh,
	// never cached, so a demoted Web viewer loses the host-only windows on its next frame.
	static bool IsActiveWeb(const ViewerUiContext &ctx)
	{
		return ctx.host == ViewerUiContext::Host::kWeb && ctx.role && ctx.role().active &&
		       MutationAllowed(ctx.may_mutate);
	}
	// The viewers that may use the host's tooling (GuiPlugins, SpecEditor, Quit): the native window, and a Web viewer
	// while it is Active. File dialogs, config files, Picture-in-Picture and Graphics Mode stay native-only.
	static bool HasHostTooling(const ViewerUiContext &ctx) { return IsNative(ctx) || IsActiveWeb(ctx); }
	// Width over height of the view `ctx` draws the scene in.
	float AspectRatio(const ViewerUiContext &ctx) const;
	// Resets a non-native context's model-dependent state where the model load
	// path resets the native context's: the selection and perturb after every
	// model change, the camera only when the native camera is reset too (or
	// when its camera or body no longer exists).
	void ResetForModelChange(ViewerUiContext &ctx);

	// The UI build shared by the native window and Web viewers. The physics lock
	// must be held.
	void BuildUi(ViewerUiContext &ctx);
	// Native-only UI: GuiPlugin windows (menu items live in MainMenuGui).
	// `native` also restores window state from the host's settings file; a Web context never touches it.
	void HostOnlyGui(bool native);

	void HandleWindowEvents();
	void HandleMouseEvents(ViewerUiContext &ctx);
	void HandleKeyboardEvents(ViewerUiContext &ctx);

	void ProcessPendingLoads();
	void RunSimReload(const std::function<void(std::string)> &done);
	void RunSimLoad(const SimControl::ModelSource &source, const std::function<void(std::string)> &done);

	void MainMenuGui(ViewerUiContext &ctx);
	void ViewerRoleGui(ViewerUiContext &ctx);
	void ToolBarGui(ViewerUiContext &ctx);
	void StatusBarGui(ViewerUiContext &ctx);
	void HelpGui();
	void FileDialogGui(ViewerUiContext &ctx);
	void ModelOptionsGui(ViewerUiContext &ctx);
	void DataInspectorGui(ViewerUiContext &ctx);
	void SpecExplorerGui(ViewerUiContext &ctx);
	void SpecEditorGui(ViewerUiContext &ctx);

	// Gives a model that was loaded without a spec (e.g. from .mjb) its spec from the host, once: SpecExplorer and
	// SpecEditor share it. Does nothing while a spec is present, so edits are never overwritten. Only the model the
	// host installed qualifies (see live_spec_claimed_). A host failure is reported once per model and not retried
	// until the model changes. Returns whether a spec is present afterwards.
	bool EnsureLiveSpec();

	mjSpec *spec() { return model_holder_->spec(); }
	mjModel *model() { return model_holder_->model(); }
	mjData *data() { return model_holder_->data(); }
	bool has_spec() const { return model_holder_ && model_holder_->spec(); }
	bool has_model() const { return model_holder_ && model_holder_->model(); }
	bool has_data() const { return model_holder_ && model_holder_->data(); }

	std::span<const std::byte> RenderToTexture(mjvCamera *camera, int width, int height);

	std::unique_ptr<Window> window_;
	std::unique_ptr<Renderer> renderer_;
	std::unique_ptr<ModelHolder> model_holder_;
	std::unique_ptr<ModelScene> model_scene_;
	std::unique_ptr<ImguiBridge> imgui_bridge_;

	mutable std::mutex physics_mutex_;
#ifndef __EMSCRIPTEN__
	void PhysicsThreadLoop();
	std::thread physics_thread_;
	std::atomic<bool> stop_physics_thread_{ false };
#endif

	std::string app_title_;
	std::string ini_path_;
	bool hide_window_;
	bool render_backend_;

	ModelKind model_kind_ = kEmptyModel;
	std::string model_path_;
	std::string load_error_;
	bool load_failed_ = false;

	// Cached previous state.
	std::vector<std::byte> last_buffer_;
	std::string last_content_type_;
	StepControl::PauseState last_pause_state_ = StepControl::PauseState::kNormalPaused;
	std::chrono::steady_clock::time_point last_frame_time_;
	double fps_ = 0;

	// Pending operations.
	// Each queued viewer request keeps the guard of the viewer that made it, asked again when it is applied.
	std::optional<std::string> pending_load_;
	MutationGuard pending_load_guard_;
	bool pending_reload_ = false;
	MutationGuard pending_reload_guard_;
	// An embedder's reload (SimControl::RequestReload); not gated by the viewer role.
	std::function<void(std::string)> pending_sim_reload_;
	// An embedder's model load (SimControl::RequestLoad); not gated by the viewer role.
	std::optional<std::pair<SimControl::ModelSource, std::function<void(std::string)>>> pending_sim_load_;
	bool recompile_spec_ = false;
	MutationGuard recompile_spec_guard_;
	std::function<void()> pending_op_;
	bool preserve_camera_on_load_ = false;

	// Studio components.
	StepControl step_control_;
	SimProfiler profiler_;
	SimHistory sim_history_;
	SimulationTimelineState timeline_;
	// The native viewer's guard.
	MutationGuard may_mutate_;
	// Guarded by physics_mutex_; see SetActivePerturbContext. Points at the native context until a host publishes.
	ViewerUiContext *active_perturb_ctx_ = nullptr;
	std::function<bool()> reload_world_available_;
	std::function<void(std::function<void(std::string)>)> reload_world_;
	std::function<mjSpec *(std::string &error)> ensure_live_spec_;
	std::function<std::string(std::string, std::vector<std::byte>)> web_offer_download_;
	// Whether the host's spec still describes the loaded model; see BuildModel. full_load_seen_ marks the host's own
	// initial load as consumed.
	bool live_spec_claimed_ = true;
	bool full_load_seen_    = false;
	// model_change_ at which the host could not supply a spec (not asked again until it changes) and why. An empty
	// reason means the host has none to give, which is shown as the plain "No mjSpec loaded.".
	std::optional<std::uint64_t> live_spec_failed_change_;
	std::string live_spec_error_;
	// model_change_ at which the attached spec was last logged, so the per-frame check logs once per model; starts below
	// the first model_change_ value.
	std::uint64_t live_spec_noted_change_ = 0;
	// Errors reported from other threads; shared so a late report after the App is gone stays harmless.
	struct PostedLoadError
	{
		std::mutex mutex;
		std::optional<std::string> message;
	};
	std::shared_ptr<PostedLoadError> posted_load_error_ = std::make_shared<PostedLoadError>();
	std::function<void(const std::string &)> log_debug_;
	SpecEditor spec_editor_;
	// Window state storage (e.g. collapsing header open/closed state), keyed
	// "<window name>/<id>", which ImGui does not serialize. Entries stay
	// pending until their window is first created.
	KeyValues window_state_storage_;

	mjVFS vfs_;
	mjvCamera camera_;
	mjvPerturb perturb_;
	mjvOption vis_options_;
	mjvScene plugin_scene_;
	mjtByte render_flags_[mjNRNDFLAG];

	std::vector<std::string> search_paths_;

	std::array<mjTimerStat, mjNTIMER> timer_prev_ = {};
	UiState ui_;
	UiTempState tmp_;

	ViewerUiContext native_ui_context_;
	ImPlotContext *implot_context_ = nullptr;
	// Counts model replacements and recompiles; contexts compare it with ViewerUiContext::model_change.
	std::uint64_t model_change_ = 0;
	// Counts the loads that reset the native camera to the model's default; contexts compare it with
	// ViewerUiContext::camera_reset.
	std::uint64_t camera_reset_ = 0;

	SimControl sim_control_{ &step_control_, &tmp_.speed_index };
};

} // namespace mujoco::studio

#endif // MUJOCO_STUDIO_APP_H_
