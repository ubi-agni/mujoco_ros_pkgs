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
// guarded viewer actions and the Web UI frame; embedder reset, reload and model load hooks; speed init re-applies the
// preset; a browser-moved camera is left alone.

#include "studio/app.h"

#include <algorithm>
#include <array>
#include <cfloat>
#include <charconv>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <filesystem>
#include <fstream>
#include <functional>
#include <ios>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <unordered_map>
#include <utility>
#include <variant>
#include <vector>

#include <imgui.h>
#include <imgui_internal.h>
#include <implot.h>
#include "webp/encode.h"
#include "webp/types.h"
#include <mujoco/mjrfilament.h>
#include <mujoco/mujoco.h>
#include "render/filament/support/imgui_bridge.h"
#include "render/filament/support/renderer.h"
#include "studio/hal/graphics_mode.h"
#include "studio/hal/vulkan_probe.h"
#include "studio/hal/window.h"
#include "studio/render/model_scene.h"
#include "studio/sim/model_holder.h"
#include "studio/sim/step_control.h"
#include "studio/ux/camera_control.h"
#include "studio/ux/console.h"
#include "studio/ux/file_dialog.h"
#include "studio/ux/gui.h"
#include "studio/ux/gui_helpers.h"
#include "studio/ux/gui_spec.h"
#include "studio/ux/imgui_widgets.h"
#include "studio/ux/interaction.h"
#include "studio/ux/picture_gui.h"
#include "studio/ux/plugin.h"

namespace mujoco::studio {

using PauseState = StepControl::PauseState;

static void ToggleFlag(mjtByte &flag)
{
	flag = flag ? 0 : 1;
}

static void ToggleWindow(bool &window)
{
	window                             = !window;
	ImGui::GetIO().WantSaveIniSettings = true;
}

static std::string CheckPathForFile(const std::filesystem::path &path, std::string_view filename)
{
	std::filesystem::path resolved = path / filename;
	if (std::filesystem::exists(resolved)) {
		return resolved.string();
	}
	resolved += ".xml";
	if (std::filesystem::exists(resolved)) {
		return resolved.string();
	}
	return "";
}

// Attempts to find a file with the given name by recursively searching the
// given search paths.
static std::string ResolveFile(std::string_view filename, const std::vector<std::string> &search_paths)
{
	if (std::filesystem::exists(filename)) {
		return std::string(filename);
	}

	std::string resolved;
	for (const std::string &path : search_paths) {
		if (!std::filesystem::exists(path) || !std::filesystem::is_directory(path)) {
			continue;
		}

		resolved = CheckPathForFile(std::filesystem::path(path), filename);
		if (!resolved.empty()) {
			return resolved;
		}

		std::vector<std::filesystem::path> entries;
		for (const auto &it : std::filesystem::recursive_directory_iterator(path)) {
			entries.push_back(it.path());
		}
		std::sort(entries.begin(), entries.end());
		for (const auto &entry : entries) {
			resolved = CheckPathForFile(entry, filename);
			if (!resolved.empty()) {
				return resolved;
			}
		}
	}
	return std::string(filename);
}

// Exports the given image (assumed to be RGB888) to a webp file.
static void SaveToWebp(int width, int height, const std::byte *data, const std::string &filename)
{
	uint8_t *webp     = nullptr;
	const size_t size = WebPEncodeLosslessRGB(reinterpret_cast<const uint8_t *>(data), width, height, width * 3, &webp);
	std::ofstream file(filename, std::ios::binary);
	file.write(reinterpret_cast<const char *>(webp), size);
	file.close();
	WebPFree(webp);
}

static constexpr const char *ICON_RELOAD_MODEL = ICON_FA_REFRESH;
static constexpr const char *ICON_RESET_MODEL  = ICON_FA_UNDO;
static constexpr const char *ICON_UNDO_SPEC    = ICON_FA_UNDO;
static constexpr const char *ICON_REDO_SPEC    = ICON_FA_REPEAT;

App::App(Config config)
    : app_title_(std::move(config.title))
    , ini_path_(std::move(config.ini_path))
    , hide_window_(config.hide_window)
    , render_backend_(config.render_backend)
    , may_mutate_(std::move(config.may_mutate))
    , reload_world_available_(std::move(config.reload_world_available))
    , reload_world_(std::move(config.reload_world))
    , ensure_live_spec_(std::move(config.ensure_live_spec))
    , web_offer_download_(std::move(config.web_offer_download))
    , log_debug_(std::move(config.log_debug))
    , native_ui_context_(ViewerUiContext::Host::kNative, may_mutate_, std::move(config.viewer_role),
                         std::move(config.take_control))
{
	sim_control_.SetHooks({ .reset = [this] { ResetPhysics(); },
	                        .reload =
	                            [this](std::function<void(std::string)> done) {
		                            if (pending_sim_reload_) {
			                            pending_sim_reload_("superseded by a newer reload request");
		                            }
		                            pending_sim_reload_ = std::move(done);
	                            },
	                        .load =
	                            [this](SimControl::ModelSource source, std::function<void(std::string)> done) {
		                            if (pending_sim_load_) {
			                            pending_sim_load_->second("superseded by a newer load request");
		                            }
		                            pending_sim_load_.emplace(std::move(source), std::move(done));
	                            } });
	active_perturb_ctx_             = &native_ui_context_;
	native_ui_context_.camera       = &camera_;
	native_ui_context_.perturb      = &perturb_;
	native_ui_context_.vis_options  = &vis_options_;
	native_ui_context_.render_flags = render_flags_;
	native_ui_context_.theme        = &ui_.theme;
	native_ui_context_.font_scale   = &ui_.font_scale;
	// SpecEditorGui swaps in the guard of the viewer drawing it (native, or an Active Web viewer) for its duration.
	spec_editor_.SetMutationGuard(may_mutate_);
	Console::Init();
	SwitchGraphicsMode(config.width, config.height, config.gfx_mode);

	if (config.initial_theme.has_value()) {
		ui_.theme = *config.initial_theme;
	}

	implot_context_ = ImPlot::CreateContext();
	mj_defaultVFS(&vfs_);
	mjv_defaultPerturb(&perturb_);
	mjv_defaultCamera(&camera_);
	mjv_defaultOption(&vis_options_);
	// ADR-0012: group 2 is collision; hide it in the interactive Studio view by default.
	vis_options_.geomgroup[2] = 0;
	for (int i = 0; i < mjNRNDFLAG; i++) {
		render_flags_[i] = (mjRNDSTRING[i][1][0] == '1');
	}
	std::memset(&plugin_scene_, 0, sizeof(mjvScene));
	mjv_makeScene(nullptr, &plugin_scene_, 2000);

	profiler_.Clear();

	step_control_.SetPreStepCallback([this](const mjModel *m, mjData *d) { PreStep(m, d); });
	step_control_.SetPostStepCallback([this](const mjModel *m, mjData *d) { PostStep(m, d); });

	LoadSettings();

	// Host param (ROS num_mj_threads) wins over ini: same as the old Env owner.
	if (config.num_mj_threads.has_value()) {
		const int available = std::max(0, static_cast<int>(std::thread::hardware_concurrency()) - 1);
		int n               = std::min(*config.num_mj_threads, available);
		if (n < 2) {
			n = 0;
		}
		ui_.nthread            = n;
		tmp_.update_threadpool = true;
	}

#ifndef __EMSCRIPTEN__
	physics_thread_ = std::thread(&App::PhysicsThreadLoop, this);
#endif
}

App::~App()
{
#ifndef __EMSCRIPTEN__
	stop_physics_thread_.store(true);
	if (physics_thread_.joinable()) {
		physics_thread_.join();
	}
#endif
	// ImGui's autosave is on a timer and covers only state it tracks, so recent
	// changes and plugin visibility would be lost. window_ owns the ImGui context
	// and outlives this body.
	SaveConfig(native_ui_context_);
	ImPlot::DestroyContext(implot_context_);
	mjv_freeScene(&plugin_scene_);
	model_holder_.reset();
	mj_deleteVFS(&vfs_);
}

#ifndef __EMSCRIPTEN__
void App::PhysicsThreadLoop()
{
	while (!stop_physics_thread_.load()) {
		{
			std::unique_lock<std::mutex> lock(physics_mutex_);
			if (tmp_.file_dialog == UiTempState::FileDialog_None) {
				UpdatePhysics();
			}
		}
		std::this_thread::sleep_for(std::chrono::milliseconds(1));
	}
}
#endif

// Points the Filament editor window at `scene` (null unbinds). Without a bound scene its window stays empty.
static void BindFilamentEditorScene(mjrfScene *scene)
{
	ForEachPlugin<GuiPlugin>([&](auto *plugin) {
		if (std::string_view(plugin->name) == "Filament") {
			plugin->data = scene;
		}
	});
}

void App::SwitchGraphicsMode(int width, int height, GraphicsMode mode)
{
	if (!render_backend_ && !IsHeadless(mode)) {
		throw std::invalid_argument("App: a host without a render backend must be headless, not '" +
		                            std::string(GraphicsModeToString(mode)) + "'");
	}
	// Before anything is torn down: Filament cannot report a missing Vulkan device, it ends the process. A host
	// without a render backend creates no Filament, so it needs no Vulkan device either.
	if (render_backend_ && IsVulkan(mode)) {
		if (const std::string &reason = VulkanUnavailableReason(); !reason.empty()) {
			throw std::runtime_error("Vulkan rendering is unavailable: " + reason);
		}
	}
	BindFilamentEditorScene(nullptr);
	model_scene_.reset();
	imgui_bridge_.reset();
	renderer_.reset();
	window_.reset();

	Window::Config window_config;
	window_config.gfx_mode    = mode;
	window_config.hide_window = hide_window_;
	window_                   = std::make_unique<Window>(app_title_, width, height, window_config);

	// No render backend: no renderer and no ImGui bridge, so Render() and the scene stay inert. The native Dear ImGui
	// context still builds frames without drawing them; its font texture is never serviced, which Dear ImGui allows.
	if (render_backend_) {
		mjrfContextConfig renderer_config;
		mjrf_defaultContextConfig(&renderer_config);
		renderer_config.native_window      = window_->GetNativeWindowHandle();
		renderer_config.software_rendering = IsSoftware(mode);
		renderer_config.graphics_api = IsOpenGl(mode) || IsWebGl(mode) ? mjGRAPHICS_API_OPENGL : mjGRAPHICS_API_VULKAN;
		renderer_                    = std::make_unique<Renderer>(renderer_config);
		if (log_debug_) {
			const char *env = std::getenv("MUJOCO_FILAMENT_FEATURE_LEVEL");
			log_debug_("Filament tier chosen: active=FEATURE_LEVEL_" + std::to_string(renderer_->GetFeatureLevel()) +
			           " (MUJOCO_FILAMENT_FEATURE_LEVEL=" + (env && *env ? env : "unset") + ")");
		}

		// Define two render targets: one for rendering to the window, and one for
		// RenderToTexture.
		mjrfRenderTargetConfig config;
		mjrf_defaultRenderTargetConfig(&config);
		config.color_format = mjPIXEL_FORMAT_RGB8;
		config.depth_format = mjPIXEL_FORMAT_DEPTH32F;
		renderer_->CreateRenderTarget("pixels", config);
		renderer_->CreateRenderTarget("tmp", config);
		BindFilamentEditorScene(renderer_->GetScene("studio"));

		imgui_bridge_ = std::make_unique<ImguiBridge>(renderer_->GetContext(), renderer_->GetScene("ux"));
	}

	// TODO: Figure out why this breaks on some platforms.
	// LoadSettings();
	if (ui_.window_width > 0 && ui_.window_height > 0) {
		window_->Resize(ui_.window_width, ui_.window_height);
	}
}

bool App::RequestModelLoad(ViewerUiContext &ctx, std::string model_file)
{
	if (!MutationAllowed(ctx.may_mutate)) {
		WarnMutationDenied("model load");
		return false;
	}
	pending_load_       = std::move(model_file);
	pending_load_guard_ = ctx.may_mutate;
	return true;
}

bool App::RequestModelReload(ViewerUiContext &ctx)
{
	if (!MutationAllowed(ctx.may_mutate)) {
		WarnMutationDenied("model reload");
		return false;
	}
	pending_reload_       = true;
	pending_reload_guard_ = ctx.may_mutate;
	return true;
}

bool App::ReloadWorldAvailable() const
{
	return reload_world_available_ && reload_world_ && reload_world_available_();
}

bool App::RequestReloadWorld(ViewerUiContext &ctx)
{
	if (!MutationAllowed(ctx.may_mutate)) {
		WarnMutationDenied("world reload");
		return false;
	}
	if (!ReloadWorldAvailable()) {
		WarnMutationDenied("world reload (no description bundle session)");
		return false;
	}
	reload_world_([posted = posted_load_error_](std::string error) {
		const std::lock_guard<std::mutex> lock(posted->mutex);
		posted->message = std::move(error);
	});
	return true;
}

bool App::EnsureLiveSpec()
{
	if (has_spec()) {
		if (log_debug_ && live_spec_noted_change_ != model_change_) {
			log_debug_("Lazy Spec: spec already attached, not seeding again");
		}
		live_spec_noted_change_ = model_change_;
		return true;
	}
	// Without a host spec the model keeps the quiet "No mjSpec loaded." state; nothing is reported.
	if (!ensure_live_spec_ || !live_spec_claimed_ || !has_model() || live_spec_failed_change_ == model_change_) {
		return false;
	}

	const auto fail = [&](const std::string &why) {
		live_spec_failed_change_ = model_change_;
		live_spec_error_         = why;
		RecordLoadError("No spec for this model: " + why);
		if (log_debug_) {
			log_debug_("Lazy Spec: not attached: " + why);
		}
		return false;
	};

	std::string error;
	std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> host_spec(ensure_live_spec_(error), &mj_deleteSpec);
	if (!host_spec) {
		// No spec and no reason: the host has none to give, which is not a failure.
		if (error.empty()) {
			live_spec_failed_change_ = model_change_;
			live_spec_error_.clear();
			if (log_debug_) {
				log_debug_("Lazy Spec: the host has no spec for this model");
			}
			return false;
		}
		return fail(error);
	}
	model_holder_->AttachSpec(host_spec.release());
	spec_editor_.Reset(*spec());
	live_spec_noted_change_ = model_change_;
	if (log_debug_) {
		log_debug_("Lazy Spec: attached, SpecEditor seeded");
	}
	return true;
}

bool App::RequestUnload(ViewerUiContext &ctx)
{
	if (!MutationAllowed(ctx.may_mutate)) {
		WarnMutationDenied("model unload");
		return false;
	}
	// An empty path loads the empty model.
	pending_load_       = std::string();
	pending_load_guard_ = ctx.may_mutate;
	return true;
}

bool App::RequestRecompile(ViewerUiContext &ctx)
{
	if (!MutationAllowed(ctx.may_mutate)) {
		WarnMutationDenied("spec compile");
		return false;
	}
	recompile_spec_       = true;
	recompile_spec_guard_ = ctx.may_mutate;
	return true;
}

bool App::RequestSingleStep(ViewerUiContext &ctx)
{
	if (!MutationAllowed(ctx.may_mutate)) {
		WarnMutationDenied("single step");
		return false;
	}
	step_control_.RequestSingleStep();
	return true;
}

bool App::RequestQuit(ViewerUiContext &ctx)
{
	// Ends the host process: the native window, or a Web viewer while it holds Active (the only operator of a
	// remote-only host).
	if (!HasHostTooling(ctx) || !MutationAllowed(ctx.may_mutate)) {
		WarnMutationDenied("quit");
		return false;
	}
	tmp_.should_exit = true;
	return true;
}

bool App::RequestWindowClose(ViewerUiContext &ctx)
{
	if (!IsNative(ctx) || !MutationAllowed(ctx.may_mutate)) {
		WarnMutationDenied("window close");
		return false;
	}
	tmp_.should_exit = true;
	return true;
}

bool App::SetThreadCount(ViewerUiContext &ctx, int nthread)
{
	if (!MutationAllowed(ctx.may_mutate)) {
		WarnMutationDenied("thread count");
		return false;
	}
	ui_.nthread            = nthread;
	tmp_.update_threadpool = true;
	return true;
}

bool App::SelectKeyframe(ViewerUiContext &ctx, int key)
{
	return RunIfAllowed(ctx.may_mutate, "keyframe selection", [&] {
		tmp_.key_idx = key;
		ResetPhysics();
	});
}

bool App::OpenFileDialog(ViewerUiContext &ctx, FileDialog kind)
{
	if (!IsNative(ctx) || !MutationAllowed(ctx.may_mutate)) {
		WarnMutationDenied("file dialog");
		return false;
	}
	tmp_.file_dialog = kind;
	return true;
}

bool App::SaveConfig(ViewerUiContext &ctx)
{
	if (!IsNative(ctx) || !MutationAllowed(ctx.may_mutate)) {
		WarnMutationDenied("save config");
		return false;
	}
	SaveSettings();
	return true;
}

bool App::ResetConfig(ViewerUiContext &ctx)
{
	if (!IsNative(ctx) || !MutationAllowed(ctx.may_mutate)) {
		WarnMutationDenied("reset config");
		return false;
	}
	::mujoco::studio::ResetConfig(ini_path_);
	LoadSettings();
	return true;
}

bool App::MaybeSaveSettings(ViewerUiContext &ctx)
{
	ImGuiIO &io = ImGui::GetIO();
	if (!io.WantSaveIniSettings) {
		return false;
	}
	io.WantSaveIniSettings = false;
	// Not a viewer action, so a refusal is silent: Dear ImGui asks again after every layout change.
	if (!IsNative(ctx) || !MutationAllowed(ctx.may_mutate)) {
		return false;
	}
	SaveSettings();
	return true;
}

bool App::SaveModel(ViewerUiContext &ctx, const std::string &path, ModelFormat format)
{
	if (!IsNative(ctx) || !MutationAllowed(ctx.may_mutate)) {
		WarnMutationDenied("model save");
		return false;
	}
	if (format == ModelFormat::kXml) {
		mj_saveLastXML(path.c_str(), model(), nullptr, 0);
	} else {
		mj_saveModel(model(), path.c_str(), nullptr, 0);
	}
	return true;
}

std::string App::OfferModelDownload(ViewerUiContext &ctx, ModelFormat format)
{
	// The native window saves through its own dialog; only an Active Web viewer may take the host's model.
	if (IsNative(ctx) || !IsActiveWeb(ctx)) {
		WarnMutationDenied("model download");
		return {};
	}
	if (!web_offer_download_) {
		RecordLoadError("Save model: this host cannot offer downloads");
		return {};
	}
	if (!has_model()) {
		RecordLoadError("Save model: no model is loaded");
		return {};
	}

	std::vector<std::byte> bytes;
	const std::string stem = model()->names[0] != '\0' ? std::string(model()->names) : "model";
	std::string filename;
	if (format == ModelFormat::kMjb) {
		bytes.resize(static_cast<std::size_t>(mj_sizeModel(model())));
		mj_saveModel(model(), nullptr, bytes.data(), static_cast<int>(bytes.size()));
		filename = stem + ".mjb";
	} else {
		// XML comes from the spec the model was compiled from; a model loaded as MJB has none.
		if (!has_spec()) {
			RecordLoadError("Save model as XML needs the source MJCF, which this model (loaded as MJB) does not have; "
			                "save it as MJB");
			return {};
		}
		char error[1000] = { 0 };
		std::string text(1 << 16, '\0');
		int result = mj_saveXMLString(spec(), text.data(), static_cast<int>(text.size()), error, sizeof(error));
		if (result > 0) {
			// Too small: the result is the size needed.
			text.assign(static_cast<std::size_t>(result) + 1, '\0');
			result = mj_saveXMLString(spec(), text.data(), static_cast<int>(text.size()), error, sizeof(error));
		}
		if (result != 0) {
			RecordLoadError(std::string("Save model as XML failed: ") + error);
			return {};
		}
		text.resize(std::strlen(text.c_str()));
		bytes.resize(text.size());
		std::memcpy(bytes.data(), text.data(), text.size());
		filename = stem + ".xml";
	}
	if (bytes.empty()) {
		RecordLoadError("Save model failed: the model has no bytes");
		return {};
	}
	std::string url = web_offer_download_(std::move(filename), std::move(bytes));
	if (url.empty()) {
		RecordLoadError("Save model: the host could not offer the download");
	}
	return url;
}

bool App::RequestModelDownload(ViewerUiContext &ctx, ModelFormat format)
{
	const std::string url = OfferModelDownload(ctx, format);
	if (url.empty()) {
		return false;
	}
	// The Web UI port sends clipboard text with this prefix to the browser as a URL to open.
	ImGui::SetClipboardText(("\x01OPEN_URL:" + url).c_str());
	return true;
}

bool App::RequestDroppedModelLoad(ViewerUiContext &ctx, std::string model_file,
                                  const std::function<std::string(std::string)> &prepare)
{
	if (IsNative(ctx)) {
		throw std::logic_error("RequestDroppedModelLoad needs a Web viewer context");
	}
	if (!MutationAllowed(ctx.may_mutate)) {
		WarnMutationDenied("model load");
		return false;
	}
	if (prepare) {
		model_file = prepare(std::move(model_file));
		if (model_file.empty()) {
			return false;
		}
	}
	std::unique_lock<std::mutex> lock(physics_mutex_);
	return RequestModelLoad(ctx, std::move(model_file));
}

void App::InitEmptyModel()
{
	std::unique_lock<std::mutex> lock(physics_mutex_);
	BuildModel(EmptyModel{});
}

void App::LoadModelFromFile(const std::string &filepath)
{
	std::unique_lock<std::mutex> lock(physics_mutex_);
	BuildModel(FileModel{ filepath });
}

void App::LoadModelFromBuffer(std::span<const std::byte> buffer, std::string_view content_type,
                              std::string_view filename)
{
	std::unique_lock<std::mutex> lock(physics_mutex_);
	BuildModel(BufferModel{ .buffer = buffer, .content_type = content_type, .name = filename });
}

void App::LoadKeyframe(std::string_view keyframe)
{
	std::unique_lock<std::mutex> lock(physics_mutex_);
	if (!has_model() || !has_data() || model()->nkey <= 0) {
		return;
	}
	const mjModel *m = model();
	int id           = mj_name2id(m, mjOBJ_KEY, std::string(keyframe).c_str());
	if (id >= 0 && id < m->nkey) {
		tmp_.key_idx = id;
		ResetPhysics();
		return;
	}

	if (!keyframe.empty()) {
		int parsed     = -1;
		auto [ptr, ec] = std::from_chars(keyframe.data(), keyframe.data() + keyframe.size(), parsed);
		if (ec == std::errc() && ptr == keyframe.data() + keyframe.size() && parsed >= 0 && parsed < m->nkey) {
			tmp_.key_idx = parsed;
			ResetPhysics();
			return;
		}
	}
}

App::KeyframeSelection App::CaptureKeyframeSelection(bool is_reload) const
{
	KeyframeSelection saved;
	saved.is_reload = is_reload;
	saved.key_idx   = tmp_.key_idx;
	if (is_reload && has_model()) {
		const mjModel *m = model_holder_->model();
		if (tmp_.key_idx >= 0 && tmp_.key_idx < m->nkey) {
			if (const char *name = mj_id2name(m, mjOBJ_KEY, tmp_.key_idx)) {
				saved.key_name = name;
			}
		}
		saved.all_old_names.reserve(m->nkey);
		for (int k = 0; k < m->nkey; ++k) {
			if (const char *name = mj_id2name(m, mjOBJ_KEY, k)) {
				saved.all_old_names.push_back(name);
			} else {
				saved.all_old_names.push_back("");
			}
		}
	}
	return saved;
}

void App::RestoreKeyframeSelection(const KeyframeSelection &saved)
{
	if (!saved.is_reload || !has_model() || saved.key_idx < 0) {
		tmp_.key_idx = -1;
		return;
	}
	const mjModel *m = model();
	if (!saved.key_name.empty()) {
		int id = mj_name2id(m, mjOBJ_KEY, saved.key_name.c_str());
		if (id >= 0) {
			tmp_.key_idx = id;
			return;
		}
		if (saved.key_idx >= 0 && saved.key_idx < m->nkey && mj_id2name(m, mjOBJ_KEY, saved.key_idx) == nullptr) {
			tmp_.key_idx = saved.key_idx;
			return;
		}
		tmp_.key_idx = -1;
		return;
	} else {
		if (saved.key_idx >= 0 && saved.key_idx < m->nkey) {
			const char *new_name = mj_id2name(m, mjOBJ_KEY, saved.key_idx);
			if (new_name == nullptr) {
				tmp_.key_idx = saved.key_idx;
				return;
			}
			bool shifted_from_other = false;
			for (size_t i = 0; i < saved.all_old_names.size(); ++i) {
				if (static_cast<int>(i) != saved.key_idx && saved.all_old_names[i] == new_name) {
					shifted_from_other = true;
					break;
				}
			}
			if (!shifted_from_other) {
				tmp_.key_idx = saved.key_idx;
				return;
			}
		}
		tmp_.key_idx = -1;
	}
}

void App::UpdateFilePaths(const std::string &resolved_path)
{
	if (!resolved_path.empty()) {
		const std::filesystem::path path(resolved_path);
		const std::string base_path                            = path.parent_path().string() + "/";
		const std::string model_name                           = path.stem().string();
		tmp_.last_path[UiTempState::FileDialog_Load]           = base_path + model_name + ".xml";
		tmp_.last_path[UiTempState::FileDialog_SaveMjb]        = base_path + model_name + "_saved.mjb";
		tmp_.last_path[UiTempState::FileDialog_SaveXml]        = base_path + model_name + "_saved.xml";
		tmp_.last_path[UiTempState::FileDialog_PrintModel]     = base_path + model_name + "_MJMODEL.TXT";
		tmp_.last_path[UiTempState::FileDialog_PrintData]      = base_path + model_name + "_MJDATA.TXT";
		tmp_.last_path[UiTempState::FileDialog_SaveScreenshot] = base_path + "screenshot.webp";
	}
}

void App::SetLoadError(std::string error)
{
	BuildModel(EmptyModel{});
	RecordLoadError(error);
	load_failed_ = true;
}

void App::RecordLoadError(std::string_view error)
{
	load_error_ = error;
	if (!load_error_.empty()) {
		Console::Get().Log(mjLOG_ERROR, load_error_);
	}
}

void App::ResetPhysics(bool notify_plugins)
{
	if (has_model() && has_data()) {
		if (tmp_.key_idx >= model()->nkey || tmp_.key_idx < -1) {
			tmp_.key_idx = -1;
		}
		mj_resetDataKeyframe(model(), data(), tmp_.key_idx);
		mj_forward(model(), data());
		if (notify_plugins) {
			ForEachPlugin<ModelPlugin>([&](auto *plugin) {
				if (plugin->post_reset) {
					plugin->post_reset(plugin, model(), data());
				}
			});
		}
	}
	ResetHistory(sim_history_, timeline_, has_model() ? model() : nullptr, has_data() ? data() : nullptr);
	timer_prev_ = {};
	profiler_.ResetTimers();
}

void App::SetActivePerturbContext(ViewerUiContext *ctx)
{
	std::unique_lock<std::mutex> lock(physics_mutex_);
	if (active_perturb_ctx_ && active_perturb_ctx_ != ctx) {
		// A demoted viewer's drag must not wait for a step or a mouse event to disarm, nor replay if it regains Active.
		active_perturb_ctx_->perturb->active  = 0;
		active_perturb_ctx_->perturb->active2 = 0;
	}
	active_perturb_ctx_ = ctx;
}

void App::UpdatePhysics()
{
	if (!has_model()) {
		return;
	}

	if (tmp_.update_threadpool) {
		mju_threadpool(data(), ui_.nthread);
		tmp_.update_threadpool = false;
	}

	bool plugin_stepped = false;
	ForEachPlugin<ModelPlugin>([&](auto *plugin) {
		if (plugin->do_update) {
			if (plugin->do_update(plugin, model(), data())) {
				plugin_stepped = true;
			}
		}
	});

	bool stepped = plugin_stepped;
	if (!plugin_stepped) {
		// The one apply site. The Active viewer's live guard decides on every step, never a snapshot, so a viewer that
		// lost Active since the host last published applies nothing. No source (vacant) takes the deny path on the
		// native perturb, which also clears its force.
		const MutationGuard no_guard;
		const ViewerUiContext *source = active_perturb_ctx_;
		const MutationGuard &guard    = source ? source->may_mutate : no_guard;
		mjvPerturb *pert              = source ? source->perturb : &perturb_;
		// A Web perturb is reset lazily by its next UI frame, so after a model swap it can still name a body or flex
		// the new model does not have.
		if (!IsPerturbSelectionValid(model(), *pert)) {
			ResetPerturbForModelChange(pert);
		}
		ApplyViewerPerturb(guard, model(), data(), pert, step_control_.GetPauseState() == PauseState::kNormalPaused);

		StepControl::Status status = step_control_.Advance(model(), data());
		if (status == StepControl::Status::kPaused) {
			profiler_.Update(model(), data());
		} else if (status == StepControl::Status::kOk) {
			stepped = true;
		} else if (status == StepControl::Status::kAutoReset) {
			ResetPhysics();
		} else if (status == StepControl::Status::kDiverged) {
			// The engine reported the divergence with mju_warning, which adds it to
			// the Console.
			stepped = true;
		}
	}

	if (stepped) {
		profiler_.Update(model(), data());
		if (plugin_stepped) {
			RecordHistoryFrame(sim_history_, timeline_, model(), data());
		}
	}

	plugin_scene_.ngeom = 0;
	ForEachPlugin<ScenePlugin>([&](auto *plugin) {
		if (plugin->enhance_scene) {
			plugin->enhance_scene(plugin, model(), data(), &plugin_scene_);
		}
	});
}

void App::PreStep(const mjModel *m, mjData *d)
{
	ForEachPlugin<ModelPlugin>([&](auto *plugin) {
		if (plugin->pre_step) {
			plugin->pre_step(plugin, m, d);
		}
	});
}

void App::PostStep(const mjModel *m, mjData *d)
{
	ForEachPlugin<ModelPlugin>([&](auto *plugin) {
		if (plugin->post_step) {
			plugin->post_step(plugin, m, d);
		}
	});

	RecordHistoryFrame(sim_history_, timeline_, m, d);
}

bool App::ViewerReset(ViewerUiContext &ctx)
{
	return RunIfAllowed(ctx.may_mutate, "reset / keyframe load", [&] { ResetPhysics(); });
}

void App::LoadHistory(ViewerUiContext &ctx, int offset)
{
	if (!MutationAllowed(ctx.may_mutate)) {
		WarnMutationDenied("history load");
		// Drop the scrub so the denied request is not retried every frame.
		timeline_.SetHistoryIndex(sim_history_.GetIndex());
		return;
	}
	LoadHistoryFrame(sim_history_, model(), data(), offset);
	timeline_.SetHistoryIndex(sim_history_.GetIndex());
	step_control_.SetPauseState(StepControl::PauseState::kNormalPaused);
}

void App::ApplyTimelineScrub(ViewerUiContext &ctx)
{
	// The GUI only edits timeline_.history_index; compare it against the
	// buffer's own cursor rather than a pre-GUI snapshot. A reset triggered from
	// inside the GUI (Reset button, keyframe) re-initialises both to index 0, so
	// this avoids a redundant LoadHistory(0), which would also force a pause.
	if (timeline_.history_index != sim_history_.GetIndex()) {
		LoadHistory(ctx, timeline_.history_index);
	}
}

bool App::Update()
{
	const auto now = std::chrono::steady_clock::now();
	if (last_frame_time_.time_since_epoch().count() != 0) {
		const double dt  = std::chrono::duration<double>(now - last_frame_time_).count();
		const double fps = dt > 0 ? 1.0 / dt : 0;
		fps_             = fps_ > 0 ? 0.9 * fps_ + 0.1 * fps : fps;
	}
	last_frame_time_ = now;

	const Window::Status status = window_->NewFrame();

	std::unique_lock<std::mutex> lock(physics_mutex_);

	// Execute any operations that could not be performed during the actual
	// BuildGui() flow.
	if (pending_op_) {
		pending_op_();
		pending_op_ = nullptr;
	}

	if (window_->TakeCloseRequest()) {
		RequestWindowClose(native_ui_context_);
	}
	HandleWindowEvents();
	HandleMouseEvents(native_ui_context_);
	HandleKeyboardEvents(native_ui_context_);

	ProcessPendingLoads();

	PauseState current_pause = step_control_.GetPauseState();
	if (current_pause != last_pause_state_) {
		load_error_       = "";
		last_pause_state_ = current_pause;
	}

#ifdef __EMSCRIPTEN__
	// Only update the simulation if a popup window is not open. Note that the
	// simulation itself will only update if it is not paused.
	if (tmp_.file_dialog == UiTempState::FileDialog_None) {
		UpdatePhysics();
	}
#endif

	return status == Window::Status::kRunning && !tmp_.should_exit;
}

void App::Render()
{
	const float width      = window_->GetWidth();
	const float height     = window_->GetHeight();
	const float scale      = window_->GetScale();
	const mjrRect viewport = { 0, 0, static_cast<int>(width * scale), static_cast<int>(height * scale) };

	if (!renderer_) {
		// No render backend: nothing to draw or present, but the frame still ends.
		window_->EndFrame();
		return;
	}

	if (model_scene_) {
		// Finish the prior onscreen GPU frame before mutating Filament scene objects.
		renderer_->WaitForPendingGpuWork();
		std::unique_lock<std::mutex> lock(physics_mutex_);
		model_scene_->Sync(model(), data(), viewport, &vis_options_, &perturb_, &camera_,
		                   { plugin_scene_.geoms, static_cast<size_t>(plugin_scene_.ngeom) });
	}
	imgui_bridge_->Update();

	Renderer::View views[2] = { GetSceneView(), GetUxView() };
	renderer_->ResizeRenderTarget(Renderer::kWindowRenderTarget, viewport.width, viewport.height);

	auto target = renderer_->GetRenderTargetHandle("pixels");
	if (IsHeadless(window_->GetGraphicsMode())) {
		renderer_->ResizeRenderTarget(target, viewport.width, viewport.height);
		views[0].render_target = target;
		views[1].render_target = target;
	}

	renderer_->Render(views);

	window_->EndFrame();
	window_->Present(renderer_->GetPixels(target));
}

std::span<const std::byte> App::RenderToTexture(mjvCamera *camera, int width, int height)
{
	if (!renderer_) {
		// An empty image must never pass for a rendered one.
		throw std::logic_error("App::RenderToTexture: this host has no render backend");
	}
	auto target = renderer_->GetRenderTargetHandle("tmp");
	renderer_->ResizeRenderTarget(target, width, height);

	Renderer::View views[1] = { GetSceneView() };
	views[0].camera         = mjv_camera2GLCamera(model(), data(), camera);
	views[0].render_target  = target;
	renderer_->Render(views);
	return renderer_->GetPixels(target);
}

Renderer::View App::GetSceneView()
{
	Renderer::View view;
	view.scene  = renderer_->GetSceneHandle("studio");
	view.camera = mjv_camera2GLCamera(model(), data(), &camera_);
	if (render_flags_[mjRND_SEGMENT]) {
		if (render_flags_[mjRND_IDCOLOR]) {
			view.draw_mode = mjDRAW_MODE_SEGMENTATION_BY_ID;
		} else {
			view.draw_mode = mjDRAW_MODE_SEGMENTATION_BY_COLOR;
		}
	} else if (render_flags_[mjRND_DEPTH]) {
		view.draw_mode = mjDRAW_MODE_DEPTH;
	} else if (render_flags_[mjRND_WIREFRAME]) {
		view.draw_mode = mjDRAW_MODE_WIREFRAME;
	} else if (vis_options_.flags[mjVIS_ISLAND]) {
		view.draw_mode = mjDRAW_MODE_ISLANDS;
	} else {
		view.draw_mode = mjDRAW_MODE_DEFAULT;
	}
	view.haze            = render_flags_[mjRND_HAZE];
	view.skybox          = render_flags_[mjRND_SKYBOX];
	view.shadows         = render_flags_[mjRND_SHADOW];
	view.reflections     = render_flags_[mjRND_REFLECTION];
	view.post_processing = render_flags_[mjRND_POST_PROCESSING];
	if (model()->vis.headlight.active) {
		view.headlight            = Renderer::View::Headlight();
		view.headlight->color[0]  = model()->vis.headlight.diffuse[0];
		view.headlight->color[1]  = model()->vis.headlight.diffuse[1];
		view.headlight->color[2]  = model()->vis.headlight.diffuse[2];
		view.headlight->intensity = model_scene_->GetHeadlightIntensity();
	}
	return view;
}

Renderer::View App::GetUxView()
{
	const int width  = window_->GetWidth() * window_->GetScale();
	const int height = window_->GetHeight() * window_->GetScale();

	Renderer::View view;
	view.scene                 = renderer_->GetSceneHandle("ux");
	view.shadows               = false;
	view.reflections           = false;
	view.post_processing       = false;
	view.camera.orthographic   = true;
	view.camera.pos[0]         = 0.0f;
	view.camera.pos[1]         = 0.0f;
	view.camera.pos[2]         = 1.0f;
	view.camera.forward[0]     = 0.0f;
	view.camera.forward[1]     = 0.0f;
	view.camera.forward[2]     = -1.0f;
	view.camera.up[0]          = 0.0f;
	view.camera.up[1]          = 1.0f;
	view.camera.up[2]          = 0.0f;
	view.camera.frustum_top    = 0.0f;
	view.camera.frustum_near   = 0.0f;
	view.camera.frustum_far    = 1.0f;
	view.camera.frustum_center = width / 2.0f;
	view.camera.frustum_width  = width / 2.0f;
	view.camera.frustum_bottom = height;
	return view;
}

// Why the running mjData cannot be copied onto `next`, or empty when it can: the state is copied by index, so
// every joint (type, name, address) and actuator (name, transmission) must line up, not just the counts.
static std::string StateMapMismatch(const mjModel &prev, const mjModel &next)
{
	auto name = [](const mjModel &m, mjtObj type, int id) {
		const char *n = mj_id2name(&m, type, id);
		return std::string(n ? n : "");
	};
	if (prev.nq != next.nq || prev.nv != next.nv || prev.nu != next.nu || prev.na != next.na) {
		return "state size changed: nq " + std::to_string(prev.nq) + "->" + std::to_string(next.nq) + ", nv " +
		       std::to_string(prev.nv) + "->" + std::to_string(next.nv) + ", nu " + std::to_string(prev.nu) + "->" +
		       std::to_string(next.nu) + ", na " + std::to_string(prev.na) + "->" + std::to_string(next.na);
	}
	if (prev.njnt != next.njnt) {
		return "joint count changed";
	}
	for (int i = 0; i < prev.njnt; ++i) {
		if (prev.jnt_type[i] != next.jnt_type[i] || prev.jnt_qposadr[i] != next.jnt_qposadr[i] ||
		    prev.jnt_dofadr[i] != next.jnt_dofadr[i] || name(prev, mjOBJ_JOINT, i) != name(next, mjOBJ_JOINT, i)) {
			return "joint " + std::to_string(i) + " ('" + name(prev, mjOBJ_JOINT, i) + "') changed type, name or address";
		}
	}
	for (int i = 0; i < prev.nu; ++i) {
		if (prev.actuator_trntype[i] != next.actuator_trntype[i] ||
		    prev.actuator_trnid[2 * i] != next.actuator_trnid[2 * i] ||
		    prev.actuator_dyntype[i] != next.actuator_dyntype[i] ||
		    name(prev, mjOBJ_ACTUATOR, i) != name(next, mjOBJ_ACTUATOR, i)) {
			return "actuator " + std::to_string(i) + " ('" + name(prev, mjOBJ_ACTUATOR, i) + "') changed";
		}
	}
	return {};
}

// Carries the running dynamics onto `next_data`, whose model passed StateMapMismatch against the one it replaces.
static void CopyRunningState(const mjModel &next_model, const mjData &old_data, mjData &next_data)
{
	next_data.time = old_data.time;
	mju_copy(next_data.qpos, old_data.qpos, next_model.nq);
	mju_copy(next_data.qvel, old_data.qvel, next_model.nv);
	mju_copy(next_data.ctrl, old_data.ctrl, next_model.nu);
	mju_copy(next_data.act, old_data.act, next_model.na);
	mj_forward(&next_model, &next_data);
}

// Identity of a joint across a recompile that adds or removes objects: its name, else its body's name and its position
// among that body's joints. Empty when neither exists, so the joint cannot be matched safely.
static std::string JointKey(const mjModel &m, int joint)
{
	if (const char *name = mj_id2name(&m, mjOBJ_JOINT, joint); name && name[0]) {
		return std::string("joint:") + name;
	}
	const int body = m.jnt_bodyid[joint];
	if (const char *name = mj_id2name(&m, mjOBJ_BODY, body); name && name[0]) {
		return std::string("body:") + name + "#" + std::to_string(joint - m.body_jntadr[body]);
	}
	return {};
}

// Same for an actuator: its name, else the key of the joint it drives and its position among the unnamed actuators of
// that joint. Empty for an unnamed actuator on anything but a matchable joint.
static std::string ActuatorKey(const mjModel &m, int actuator)
{
	if (const char *name = mj_id2name(&m, mjOBJ_ACTUATOR, actuator); name && name[0]) {
		return std::string("actuator:") + name;
	}
	const int trntype = m.actuator_trntype[actuator];
	if (trntype != mjTRN_JOINT && trntype != mjTRN_JOINTINPARENT) {
		return {};
	}
	const std::string joint = JointKey(m, m.actuator_trnid[2 * actuator]);
	if (joint.empty()) {
		return {};
	}
	int ordinal = 0;
	for (int i = 0; i < actuator; ++i) {
		const char *name = mj_id2name(&m, mjOBJ_ACTUATOR, i);
		if ((!name || !name[0]) && m.actuator_trntype[i] == trntype &&
		    m.actuator_trnid[2 * i] == m.actuator_trnid[2 * actuator]) {
			++ordinal;
		}
	}
	return "unnamed:" + joint + "#" + std::to_string(ordinal);
}

// Whether an actuator of `m` drives something that lies in the flagged bodies. Deleting a body subtree also deletes
// every tendon through it and every actuator on those, so a tendon counts when any of its wraps touches the subtree.
static bool ActuatorTouchesBodies(const mjModel &m, int actuator, const std::vector<char> &in_bodies)
{
	const int id    = m.actuator_trnid[2 * actuator];
	const int other = m.actuator_trnid[2 * actuator + 1];
	switch (m.actuator_trntype[actuator]) {
		case mjTRN_JOINT:
		case mjTRN_JOINTINPARENT:
			return in_bodies[m.jnt_bodyid[id]];
		case mjTRN_SITE:
		case mjTRN_SLIDERCRANK:
			return in_bodies[m.site_bodyid[id]] || (other >= 0 && in_bodies[m.site_bodyid[other]]);
		case mjTRN_BODY:
			return in_bodies[id];
		case mjTRN_TENDON:
			for (int w = m.tendon_adr[id]; w < m.tendon_adr[id] + m.tendon_num[id]; ++w) {
				const int obj = m.wrap_objid[w];
				switch (m.wrap_type[w]) {
					case mjWRAP_JOINT:
						if (in_bodies[m.jnt_bodyid[obj]])
							return true;
						break;
					case mjWRAP_SITE:
						if (in_bodies[m.site_bodyid[obj]])
							return true;
						break;
					case mjWRAP_SPHERE:
					case mjWRAP_CYLINDER:
						if (in_bodies[m.geom_bodyid[obj]])
							return true;
						break;
					default:
						break;
				}
			}
			return false;
		default:
			return false;
	}
}

// Carries the running dynamics onto `next_data` by joint and actuator key, for a model that may have other sizes and
// addresses than the one it replaces. Joints and actuators only `next` has keep their defaults. The joints and
// actuators that belong to a subtree of `removed_bodies` (named bodies of `prev`) may have no counterpart; every other
// one must. Returns why the state cannot be carried over, or empty on success; `next_data` is then unusable.
static std::string MigrateRunningState(const mjModel &prev, const mjData &old_data, const mjModel &next,
                                       mjData &next_data, const std::vector<std::string> &removed_bodies)
{
	// A parent precedes its children in the model, so one pass flags whole subtrees.
	std::vector<char> removed(prev.nbody, 0);
	for (const std::string &name : removed_bodies) {
		const int body = mj_name2id(&prev, mjOBJ_BODY, name.c_str());
		if (body <= 0) {
			return "the body '" + name + "' to remove is not in the running model";
		}
		removed[body] = 1;
	}
	for (int b = 1; b < prev.nbody; ++b) {
		removed[b] = removed[b] || removed[prev.body_parentid[b]];
	}

	std::unordered_map<std::string, int> next_joints;
	for (int j = 0; j < next.njnt; ++j) {
		if (const std::string key = JointKey(next, j); !key.empty()) {
			next_joints.emplace(key, j);
		}
	}
	std::unordered_map<std::string, int> next_actuators;
	for (int a = 0; a < next.nu; ++a) {
		if (const std::string key = ActuatorKey(next, a); !key.empty()) {
			next_actuators.emplace(key, a);
		}
	}

	for (int j = 0; j < prev.njnt; ++j) {
		if (removed[prev.jnt_bodyid[j]]) {
			continue;
		}
		const std::string key = JointKey(prev, j);
		if (key.empty()) {
			return "joint " + std::to_string(j) + " has no name and neither has its body";
		}
		const auto found = next_joints.find(key);
		if (found == next_joints.end()) {
			return "'" + key + "' has no counterpart in the new model";
		}
		const int k = found->second;
		if (prev.jnt_type[j] != next.jnt_type[k]) {
			return "'" + key + "' changed type";
		}
		const int nq = prev.jnt_type[j] == mjJNT_FREE ? 7 : prev.jnt_type[j] == mjJNT_BALL ? 4 : 1;
		const int nv = prev.jnt_type[j] == mjJNT_FREE ? 6 : prev.jnt_type[j] == mjJNT_BALL ? 3 : 1;
		mju_copy(next_data.qpos + next.jnt_qposadr[k], old_data.qpos + prev.jnt_qposadr[j], nq);
		mju_copy(next_data.qvel + next.jnt_dofadr[k], old_data.qvel + prev.jnt_dofadr[j], nv);
	}
	for (int a = 0; a < prev.nu; ++a) {
		if (ActuatorTouchesBodies(prev, a, removed)) {
			continue;
		}
		const std::string key = ActuatorKey(prev, a);
		if (key.empty()) {
			return "actuator " + std::to_string(a) + " has no name and does not drive a matchable joint";
		}
		const auto found = next_actuators.find(key);
		if (found == next_actuators.end()) {
			return "'" + key + "' has no counterpart in the new model";
		}
		const int b = found->second;
		if (prev.actuator_dyntype[a] != next.actuator_dyntype[b] || prev.actuator_actnum[a] != next.actuator_actnum[b]) {
			return "'" + key + "' changed its activation state";
		}
		next_data.ctrl[b] = old_data.ctrl[a];
		if (prev.actuator_actnum[a] > 0) {
			mju_copy(next_data.act + next.actuator_actadr[b], old_data.act + prev.actuator_actadr[a],
			         prev.actuator_actnum[a]);
		}
	}
	next_data.time = old_data.time;
	mj_forward(&next, &next_data);
	return {};
}

bool App::BuildModel(const BuildModelInfo &info)
{
	// The host's spec describes the model the host installed: the first full load (its own initial load) and later
	// Reload world swaps. Any other full load, including a stock reload, replaces that model, so the claim ends.
	if (std::holds_alternative<FileModel>(info) || std::holds_alternative<BufferModel>(info) ||
	    std::holds_alternative<EmptyModel>(info)) {
		live_spec_claimed_ = live_spec_claimed_ && !full_load_seen_;
		full_load_seen_    = true;
	}
	if (std::holds_alternative<RecompileFromSpec>(info)) {
		// SpecEditor compile keeps the running dynamics: no OnModelLoaded, no ResetPhysics (ADR 2026-12-03-5d6f).
		const KeyframeSelection saved_key = CaptureKeyframeSelection(/*is_reload=*/true);
		try {
			ForEachPlugin<SpecEditorPlugin>([&](auto *plugin) {
				if (plugin->pre_editor_compile) {
					plugin->pre_editor_compile(plugin, spec_editor_.GetActiveSpec());
				}
			});
		} catch (const std::exception &e) {
			RecordLoadError(std::string("SpecEditor compile aborted, prior model kept: ") + e.what());
			return false;
		}
		bool rejected   = false;
		auto tmp_holder = spec_editor_.Compile(&vfs_, [&](ModelHolder &holder) {
			if (!has_model() || !has_data()) {
				return true;
			}
			const std::string mismatch = StateMapMismatch(*model(), *holder.model());
			if (!mismatch.empty()) {
				RecordLoadError("SpecEditor compile: the running state cannot be carried over (" + mismatch +
				                "); prior model kept. Reload the model to apply it.");
				rejected = true;
			}
			return !rejected;
		});
		if (!tmp_holder || rejected) {
			return false;
		}
		if (!tmp_holder->ok()) {
			RecordLoadError(tmp_holder->error());
			return false;
		}
		if (has_model() && has_data()) {
			CopyRunningState(*tmp_holder->model(), *data(), *tmp_holder->data());
		}
		model_holder_ = std::move(tmp_holder);
		// Warnings are shown but do not pause (unlike a load): an in-place compile must not stop a running sim.
		load_error_ = model_holder_->warning();
		RefreshAfterModelSwap(saved_key);
		ForEachPlugin<SpecEditorPlugin>([&](auto *plugin) {
			if (plugin->post_editor_compile) {
				plugin->post_editor_compile(plugin, spec(), model(), data());
			}
		});
	} else if (std::holds_alternative<SwapModelKeepingState>(info)) {
		// Same contract as the SpecEditor compile, for a model compiled outside of Studio (Reload world).
		if (!has_model() || !has_data()) {
			RecordLoadError("Model swap: no running state to carry over; prior model kept");
			return false;
		}
		const KeyframeSelection saved_key = CaptureKeyframeSelection(/*is_reload=*/true);
		auto tmp_holder =
		    ModelHolder::FromBuffer(std::get<SwapModelKeepingState>(info).buffer, "application/mjb", "", &vfs_);
		if (!tmp_holder->ok()) {
			RecordLoadError("Model swap: the new model did not load (" + std::string(tmp_holder->error()) +
			                "); prior model kept");
			return false;
		}
		const std::string mismatch = StateMapMismatch(*model(), *tmp_holder->model());
		if (!mismatch.empty()) {
			RecordLoadError("Model swap: the running state cannot be carried over (" + mismatch + "); prior model kept.");
			return false;
		}
		CopyRunningState(*tmp_holder->model(), *data(), *tmp_holder->data());
		model_holder_ = std::move(tmp_holder);
		load_error_   = model_holder_->warning();
		// The host composed this model from its session, so its spec describes it again.
		live_spec_claimed_ = true;
		RefreshAfterModelSwap(saved_key);
		// A later Studio reload loads what is running now, not the model the session started with.
		const auto &swapped = std::get<SwapModelKeepingState>(info).buffer;
		last_buffer_.assign(swapped.begin(), swapped.end());
		last_content_type_ = "application/mjb";
		// The swapped model has no spec to edit, like a model loaded from .mjb.
		if (spec()) {
			spec_editor_.Reset(*spec());
		} else {
			spec_editor_.Reset();
		}
		ForEachPlugin<SpecEditorPlugin>([&](auto *plugin) {
			if (plugin->post_editor_compile) {
				plugin->post_editor_compile(plugin, spec(), model(), data());
			}
		});
	} else if (std::holds_alternative<SwapSpecMigratingState>(info)) {
		// Compiles the spec first and maps the dynamics by name: the structure is meant to change, so the index-equal
		// check of the SpecEditor compile would refuse it.
		const auto &swap = std::get<SwapSpecMigratingState>(info);
		auto tmp_holder  = ModelHolder::FromSpec(swap.spec, &vfs_);
		if (!has_model() || !has_data()) {
			RecordLoadError("Spec swap: no running state to carry over; prior model kept");
			return false;
		}
		if (!tmp_holder->ok()) {
			RecordLoadError("Spec swap: the new spec did not compile (" + std::string(tmp_holder->error()) +
			                "); prior model kept");
			return false;
		}
		const std::string unmapped =
		    MigrateRunningState(*model(), *data(), *tmp_holder->model(), *tmp_holder->data(), swap.removed_bodies);
		if (!unmapped.empty()) {
			RecordLoadError("Spec swap: the running state cannot be carried over (" + unmapped + "); prior model kept.");
			return false;
		}
		const KeyframeSelection saved_key = CaptureKeyframeSelection(/*is_reload=*/true);
		model_holder_                     = std::move(tmp_holder);
		load_error_                       = model_holder_->warning();
		RefreshAfterModelSwap(saved_key);
		// The new spec is what the model is built from now; edits staged in the SpecEditor refer to the old one.
		spec_editor_.Reset(*spec());
		ForEachPlugin<SpecEditorPlugin>([&](auto *plugin) {
			if (plugin->post_editor_compile) {
				plugin->post_editor_compile(plugin, spec(), model(), data());
			}
		});
	} else if (std::holds_alternative<RecompileModel>(info)) {
		const KeyframeSelection saved_key = CaptureKeyframeSelection(/*is_reload=*/true);
		if (!model_holder_->Recompile()) {
			// The prior model is still live; replacing it with an empty one would lose the user's work.
			RecordLoadError(model_holder_->error());
			return false;
		}
		RefreshAfterModelSwap(saved_key);
		// Same host notify as SpecEditor / Attach swaps: ObjectLauncher (and any other pre_compile
		// recompile) must refresh plugins and the Web publisher's model copy. Without this, Capture
		// after a size-changing Launch keeps the old serial against a new state and BuildStatePayload
		// aborts the server.
		ForEachPlugin<SpecEditorPlugin>([&](auto *plugin) {
			if (plugin->post_editor_compile) {
				plugin->post_editor_compile(plugin, spec(), model(), data());
			}
		});
	} else if (std::holds_alternative<EmptyModel>(info)) {
		model_holder_.reset();
		native_ui_context_.curr_element = nullptr;
		mj_deleteVFS(&vfs_);
		mj_defaultVFS(&vfs_);
		model_holder_ = ModelHolder::FromSpec(mj_makeSpec(), &vfs_);
		tmp_.key_idx  = -1;
		last_buffer_.clear();
		last_content_type_.clear();
		OnModelLoaded("", kEmptyModel);
		spec_editor_.Reset(*spec());
	} else if (std::holds_alternative<FileModel>(info)) {
		auto &load                        = std::get<FileModel>(info);
		const std::string resolved_file   = ResolveFile(load.filepath, search_paths_);
		const KeyframeSelection saved_key = CaptureKeyframeSelection(preserve_camera_on_load_);
		model_holder_.reset();
		native_ui_context_.curr_element = nullptr;
		mj_deleteVFS(&vfs_);
		mj_defaultVFS(&vfs_);
		model_holder_ = ModelHolder::FromFile(resolved_file, &vfs_);
		if (model_holder_->ok()) {
			load_failed_ = false;
			last_buffer_.clear();
			last_content_type_.clear();
			RestoreKeyframeSelection(saved_key);
			OnModelLoaded(load.filepath, kModelFromFile);
			if (spec()) {
				spec_editor_.Reset(*spec());
			} else {
				spec_editor_.Reset();
			}
			UpdateFilePaths(resolved_file);
			if (model() && model()->names) {
				// Assumes the first string in the model is the name of the model
				// itself.
				window_->SetTitle(app_title_ + " : " + std::string(model()->names));
			} else {
				window_->SetTitle(app_title_ + " : " + std::filesystem::path(load.filepath).stem().string());
			}
		} else {
			SetLoadError(std::string(model_holder_->error()));
			// Keep track of the attempted load in case the user fixes the error and
			// tries to reload the same file again.
			model_path_ = resolved_file;
		}
	} else if (std::holds_alternative<BufferModel>(info)) {
		auto &load                        = std::get<BufferModel>(info);
		const KeyframeSelection saved_key = CaptureKeyframeSelection(preserve_camera_on_load_);
		model_holder_.reset();
		native_ui_context_.curr_element = nullptr;
		mj_deleteVFS(&vfs_);
		mj_defaultVFS(&vfs_);
		model_holder_ = ModelHolder::FromBuffer(load.buffer, load.content_type, load.name, &vfs_);
		if (model_holder_->ok()) {
			load_failed_ = false;
			last_buffer_.assign(load.buffer.begin(), load.buffer.end());
			last_content_type_ = std::string(load.content_type);
			RestoreKeyframeSelection(saved_key);
			OnModelLoaded(load.name, kModelFromFile);
		} else {
			SetLoadError(std::string(model_holder_->error()));
		}
		if (spec()) {
			spec_editor_.Reset(*spec());
		} else {
			spec_editor_.Reset();
		}
	}
	return true;
}

void App::RefreshAfterModelSwap(const KeyframeSelection &saved_key)
{
	++model_change_;
	native_ui_context_.curr_element = nullptr;

	// Recompiling can delete or renumber the selected body, flex or skin.
	ResetPerturbForModelChange(&perturb_);

	RestoreKeyframeSelection(saved_key);
	InitModelScene();
	ResetHistory(sim_history_, timeline_, has_model() ? model() : nullptr, has_data() ? data() : nullptr);
	timer_prev_ = {};
	profiler_.ResetTimers();
	tmp_.update_threadpool = true;
}

void App::OnModelLoaded(std::string_view filename, ModelKind model_kind)
{
	load_error_                     = "";
	native_ui_context_.curr_element = nullptr;
	++model_change_;

	// Picked ids refer to the previous model and may exceed the new model's sizes.
	ResetPerturbForModelChange(&perturb_);

	timer_prev_ = {};
	profiler_.Clear();

	if (!model_holder_->warning().empty()) {
		load_error_ = model_holder_->warning();
	}
	model_path_ = std::string(filename);

	if (model_kind_ == kEmptyModel) {
		step_control_.SetPauseState(PauseState::kUnpaused);
	}
	model_kind_ = model_kind;
	if (model_kind_ == kEmptyModel || !load_error_.empty()) {
		step_control_.SetPauseState(PauseState::kNormalPaused);
	}

	// Reset/reinitialize everything that depends on the new mjModel.
	mjModel *model = model_holder_->model();
	InitModelScene();
	ResetPhysics(/*notify_plugins=*/false);

	if (!preserve_camera_on_load_) {
		++camera_reset_;
		const int model_cam = model->vis.global.cameraid;
		if (model_cam >= 0 && model_cam < model->ncam) {
			native_ui_context_.camera_idx = SetCamera(model, &camera_, model_cam);
		} else {
			mjv_defaultFreeCamera(model, &camera_);
		}
	}
	preserve_camera_on_load_ = false;

	// Initialize the speed based on the model's default real-time setting.
	float min_error     = FLT_MAX;
	const float desired = mju_log(100 * model->vis.global.realtime);
	for (int i = 0; i < kPercentRealTime.size(); ++i) {
		const float speed = std::stof(kPercentRealTime[i]);
		if (std::isinf(speed)) {
			continue;
		}
		const float error = mju_abs(mju_log(speed) - desired);
		if (error < min_error) {
			min_error = error;
			SetSpeedIndex(i);
		}
	}

	ForEachPlugin<ModelPlugin>([&](auto *plugin) {
		if (plugin->post_model_loaded) {
			plugin->post_model_loaded(plugin, model, model_path_.c_str());
		}
	});
	tmp_.update_threadpool = true;
	last_pause_state_      = step_control_.GetPauseState();
}

void App::InitModelScene()
{
	// Ensure all entities in the scene are removed before populating it again.
	model_scene_.reset();
	if (has_model() && renderer_) {
		mjrfContext *ctx = renderer_->GetContext();
		mjrfScene *scene = renderer_->GetScene("studio");
		model_scene_     = std::make_unique<ModelScene>(ctx, scene, model(), DrawTextAt);
	}
}

// Same load as a stock reload, but the embedder is the authority, so the viewer role does not gate it. A failed
// load leaves the empty model (as the GUI does) and is reported to `done`.
void App::RunSimReload(const std::function<void(std::string)> &done)
{
	if (model_kind_ != kModelFromFile && !(model_kind_ == kEmptyModel && !model_path_.empty())) {
		done("the model was not loaded from a file, so there is nothing to reload");
		return;
	}
	const std::string path   = model_path_;
	preserve_camera_on_load_ = true;
	if (!last_buffer_.empty()) {
		const std::vector<std::byte> buffer = last_buffer_;
		const std::string content_type      = last_content_type_;
		BuildModel(BufferModel{ buffer, content_type, path });
	} else {
		BuildModel(FileModel(path));
	}
	preserve_camera_on_load_ = false;
	done(load_failed_ ? (load_error_.empty() ? std::string("the model failed to load") : load_error_) : std::string());
}

// A full load of a new model, not a reload of the current one: the camera is not kept. The embedder is the authority,
// so the viewer role does not gate it. A failed load leaves the empty model (as the GUI does) and is reported to
// `done`.
void App::RunSimLoad(const SimControl::ModelSource &source, const std::function<void(std::string)> &done)
{
	if (source.xml.empty()) {
		BuildModel(FileModel(source.path));
	} else {
		const auto *bytes = reinterpret_cast<const std::byte *>(source.xml.data());
		BuildModel(BufferModel{ { bytes, source.xml.size() }, "text/xml", "" });
	}
	done(load_failed_ ? (load_error_.empty() ? std::string("the model failed to load") : load_error_) : std::string());
}

void App::ProcessPendingLoads()
{
	std::optional<std::string> posted_error;
	{
		const std::lock_guard<std::mutex> lock(posted_load_error_->mutex);
		posted_error = std::move(posted_load_error_->message);
		posted_load_error_->message.reset();
	}
	if (posted_error) {
		RecordLoadError(*posted_error);
	}

	if (pending_sim_reload_) {
		const auto done     = std::move(pending_sim_reload_);
		pending_sim_reload_ = nullptr;
		RunSimReload(done);
	}

	if (pending_sim_load_) {
		const auto request = std::move(*pending_sim_load_);
		pending_sim_load_.reset();
		RunSimLoad(request.first, request.second);
	}

	if (TakeIfAllowed(pending_reload_guard_, pending_reload_)) {
		if (model_kind_ == kModelFromFile || (model_kind_ == kEmptyModel && !model_path_.empty())) {
			pending_load_            = model_path_;
			pending_load_guard_      = pending_reload_guard_;
			preserve_camera_on_load_ = true;
		}
	}

	// Check to see if we need to load a new model.
	if (auto taken = TakeIfAllowed(pending_load_guard_, pending_load_)) {
		std::string load_data = std::move(*taken);

		if (load_data.empty()) {
			BuildModel(EmptyModel{});
		} else if (!last_buffer_.empty() && load_data == model_path_) {
			BuildModel(BufferModel{ last_buffer_, last_content_type_, load_data });
		} else {
			BuildModel(FileModel(load_data));
		}
	}

	if (TakeIfAllowed(recompile_spec_guard_, recompile_spec_)) {
		BuildModel(RecompileFromSpec{});
	}

	ForEachPlugin<SpecEditorPlugin>([&](auto *plugin) {
		if (!plugin->take_spec_swap) {
			return;
		}
		const auto done = [&](const char *error) {
			if (plugin->model_swap_done) {
				plugin->model_swap_done(plugin, error);
			}
		};
		mjSpec *staged = nullptr;
		std::vector<std::string> removed_bodies;
		try {
			if (!plugin->take_spec_swap(plugin, has_spec() ? spec() : nullptr, &staged, &removed_bodies)) {
				return;
			}
		} catch (const std::exception &e) {
			RecordLoadError(std::string("Spec swap aborted, prior model kept: ") + e.what());
			done(load_error_.c_str());
			return;
		}
		if (BuildModel(SwapSpecMigratingState{ staged, std::move(removed_bodies) })) {
			done(nullptr);
		} else {
			done(load_error_.c_str());
		}
	});

	ForEachPlugin<SpecEditorPlugin>([&](auto *plugin) {
		if (!plugin->take_model_swap) {
			return;
		}
		const auto done = [&](const char *error) {
			if (plugin->model_swap_done) {
				plugin->model_swap_done(plugin, error);
			}
		};
		std::vector<std::byte> mjb;
		try {
			if (!plugin->take_model_swap(plugin, &mjb)) {
				return;
			}
		} catch (const std::exception &e) {
			RecordLoadError(std::string("Model swap aborted, prior model kept: ") + e.what());
			done(load_error_.c_str());
			return;
		}
		if (BuildModel(SwapModelKeepingState{ mjb })) {
			done(nullptr);
		} else {
			done(load_error_.c_str());
		}
	});

	// Allow plugins to edit the spec as well.
	ForEachPlugin<SpecEditorPlugin>([&](auto *plugin) {
		if (plugin->pre_compile) {
			if (plugin->wants_spec && plugin->wants_spec(plugin)) {
				EnsureLiveSpec();
			}
			if (plugin->pre_compile(plugin, spec(), model(), data(), &camera_)) {
				if (BuildModel(RecompileModel{}) && plugin->post_compile) {
					plugin->post_compile(plugin, spec(), model(), data());
				}
			};
		}
	});

	// Check plugins to see if we need to load a new model.
	ForEachPlugin<ModelPlugin>([&](auto *plugin) {
		if (plugin->get_model_to_load) {
			char model_name[1000]   = "";
			char content_type[1000] = "";
			int size                = 0;
			const char *buf = plugin->get_model_to_load(plugin, &size, content_type, sizeof(content_type), model_name,
			                                            sizeof(model_name));
			if (buf && buf == model_name) {
				BuildModel(FileModel(model_name));
			} else if (buf && size) {
				const std::byte *bytes = reinterpret_cast<const std::byte *>(buf);
				BuildModel(BufferModel{ { bytes, bytes + size }, content_type, model_name });
			}
		}
	});
}

void App::HandleWindowEvents()
{
	const std::string drop_file = window_->GetDropFile();
	if (!drop_file.empty()) {
		RequestModelLoad(native_ui_context_, drop_file);
	}
}

void App::HandleMouseEvents(ViewerUiContext &ctx)
{
	auto &io = ImGui::GetIO();
	if (io.WantCaptureMouse) {
		return;
	}

	if (!has_model() || !has_data()) {
		return;
	}

	// Normalize mouse positions and movement to display size.
	const float mouse_x          = io.MousePos.x / io.DisplaySize.x;
	const float mouse_y          = io.MousePos.y / io.DisplaySize.y;
	const float mouse_dx         = io.MouseDelta.x / io.DisplaySize.x;
	const float mouse_dy         = io.MouseDelta.y / io.DisplaySize.y;
	const bool is_mouse_moving   = (mouse_dx != 0.0f || mouse_dy != 0.0f);
	const bool is_any_mouse_down = ImGui::IsMouseDown(ImGuiMouseButton_Left) ||
	                               ImGui::IsMouseDown(ImGuiMouseButton_Right) ||
	                               ImGui::IsMouseDown(ImGuiMouseButton_Middle);
	const bool is_mouse_dragging = is_mouse_moving && is_any_mouse_down;

	// If no mouse buttons are down, end any active perturbations.
	if (!is_any_mouse_down) {
		ctx.perturb->active = 0;
	}

	// Handle perturbation mouse actions. Only the viewer that may mutate arms one: the step applies the Active
	// viewer's perturb alone, so a Passive drag would otherwise sit armed and fire the moment it gains Active.
	if (is_mouse_dragging && io.KeyCtrl) {
		if (!MutationAllowed(ctx.may_mutate)) {
			ctx.perturb->active  = 0;
			ctx.perturb->active2 = 0;
		} else if (ctx.perturb->select > 0 && IsPerturbSelectionValid(model(), *ctx.perturb)) {
			mjtMouse action = mjMOUSE_NONE;
			if (ImGui::IsMouseDown(ImGuiMouseButton_Left)) {
				if (io.KeyAlt) {
					action = io.KeyShift ? mjMOUSE_MOVE_H : mjMOUSE_MOVE_V;
				} else {
					action = io.KeyShift ? mjMOUSE_ROTATE_H : mjMOUSE_ROTATE_V;
				}
			} else if (ImGui::IsMouseDown(ImGuiMouseButton_Right)) {
				action = io.KeyShift ? mjMOUSE_MOVE_H : mjMOUSE_MOVE_V;
			} else if (ImGui::IsMouseDown(ImGuiMouseButton_Middle)) {
				action = mjMOUSE_ZOOM;
			}
			const mjtPertBit active =
			    (action == mjMOUSE_MOVE_V || action == mjMOUSE_MOVE_H) ? mjPERT_TRANSLATE : mjPERT_ROTATE;
			if (active != ctx.perturb->active) {
				InitPerturb(model(), data(), ctx.camera, ctx.perturb, active);
			}
			MovePerturb(model(), data(), ctx.camera, ctx.perturb, action, mouse_dx, mouse_dy);
		}
	}

	// Camera drags and wheel (Ctrl drags are left to the perturbation above). A browser that moves its camera itself
	// does it there; picking below still acts on the host.
	if (!ctx.client_moves_camera) {
		MoveCameraWithMouse(model(), ctx.camera, ctx.camera_idx == kFreeCameraIdx, ReadImGuiCameraInput());
	}

	// Left double click.
	if (ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left)) {
		PickResult picked = Pick(model(), data(), ctx.camera, mouse_x, mouse_y, AspectRatio(ctx), ctx.vis_options);
		if (picked.body >= 0) {
			ctx.perturb->select     = picked.body;
			ctx.perturb->flexselect = picked.flex;
			ctx.perturb->skinselect = picked.skin;

			// Select the corresponding element in the spec.
			ctx.curr_element = nullptr;
			if (has_spec()) {
				mjsElement *element = mjs_firstElement(spec(), mjOBJ_BODY);
				while (element) {
					if (mjs_getId(element) == picked.body) {
						ctx.curr_element = element;
						break;
					}
					element = mjs_nextElement(spec(), element);
				}
			}

			// Compute the local position of the selected object in the world.
			mjtNum tmp[3];
			mju_sub3(tmp, picked.point, data()->xpos + 3 * picked.body);
			mju_mulMatTVec(ctx.perturb->localpos, data()->xmat + 9 * picked.body, tmp, 3, 3);
		} else {
			mjv_defaultPerturb(ctx.perturb);
		}
	}

	// Right double click.
	if (ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Right)) {
		PickResult picked = Pick(model(), data(), ctx.camera, mouse_x, mouse_y, AspectRatio(ctx), ctx.vis_options);
		mju_copy3(ctx.camera->lookat, picked.point);
		if (picked.body > 0 && io.KeyCtrl) {
			// Switch camera to tracking mode and track the selected body.
			ctx.camera->type        = mjCAMERA_TRACKING;
			ctx.camera->trackbodyid = picked.body;
			ctx.camera->fixedcamid  = -1;
			ctx.camera_idx          = kTrackingCameraIdx;
		}
	}
}

void App::HandleKeyboardEvents(ViewerUiContext &ctx)
{
	if (ImGui::GetIO().WantCaptureKeyboard) {
		return;
	}

	// Vis hotkeys (F6/F7, flag/group/wireframe toggles) edit the shared vis options that Active /state follows.
	// Passive viewers must not change them; every other key (free cam, panels, ...) keeps working, so the
	// viz state is restored on exit when MutationAllowed(ctx.may_mutate) denies.
	struct VizRestore
	{
		ViewerUiContext &ctx;
		mjvOption vis;
		std::array<mjtByte, mjNRNDFLAG> render;
		explicit VizRestore(ViewerUiContext &c) : ctx(c), vis(*c.vis_options)
		{
			std::copy_n(c.render_flags, mjNRNDFLAG, render.begin());
		}
		~VizRestore()
		{
			if (!MutationAllowed(ctx.may_mutate)) {
				*ctx.vis_options = vis;
				std::copy(render.begin(), render.end(), ctx.render_flags);
			}
		}
	} viz_restore(ctx);

	constexpr auto ImGuiMod_CtrlShift = ImGuiMod_Ctrl | ImGuiMod_Shift;

	bool is_freecam_wasd = ctx.camera_idx == kFreeCameraIdx;

	// Menu shortcuts.
	if (ImGui_IsChordJustPressed(ImGuiKey_O | ImGuiMod_Ctrl)) {
		OpenFileDialog(ctx, FileDialog_Load);
	} else if (ImGui_IsChordJustPressed(ImGuiKey_S | ImGuiMod_CtrlShift)) {
		OpenFileDialog(ctx, FileDialog_SaveMjb);
	} else if (ImGui_IsChordJustPressed(ImGuiKey_S | ImGuiMod_Ctrl)) {
		OpenFileDialog(ctx, FileDialog_SaveXml);
	} else if (ImGui_IsChordJustPressed(ImGuiKey_M | ImGuiMod_Ctrl)) {
		OpenFileDialog(ctx, FileDialog_PrintModel);
	} else if (ImGui_IsChordJustPressed(ImGuiKey_D | ImGuiMod_Ctrl)) {
		OpenFileDialog(ctx, FileDialog_PrintData);
	} else if (ImGui_IsChordJustPressed(ImGuiKey_P | ImGuiMod_Ctrl)) {
		OpenFileDialog(ctx, FileDialog_SaveScreenshot);
	} else if (ImGui_IsChordJustPressed(ImGuiKey_C | ImGuiMod_Ctrl)) {
		std::string keyframe = KeyframeToString(model(), data(), false);
		MaybeSaveToClipboard(keyframe);
	} else if (ImGui_IsChordJustPressed(ImGuiKey_L | ImGuiMod_Ctrl)) {
		RequestModelReload(ctx);
	} else if (ImGui_IsChordJustPressed(ImGuiKey_Q | ImGuiMod_Ctrl)) {
		RequestQuit(ctx);
	} else if (ImGui_IsChordJustPressed(ImGuiKey_A | ImGuiMod_Ctrl)) {
		const int cam_id = model()->vis.global.cameraid;
		if (cam_id >= 0 && cam_id < model()->ncam) {
			ctx.camera_idx = SetCamera(model(), ctx.camera, cam_id);
		} else {
			mjv_defaultFreeCamera(model(), ctx.camera);
		}
	} else if (ImGui_IsChordJustPressed(ImGuiKey_Tab | ImGuiMod_Shift)) {
		ctx.inspector_panel = !ctx.inspector_panel;
	} else if (ImGui_IsChordJustPressed(ImGuiKey_Tab)) {
		ctx.options_panel = !ctx.options_panel;
	} else if (ImGui_IsChordJustPressed(ImGuiKey_Minus | ImGuiMod_Ctrl)) {
		float old_scale = *ctx.font_scale;
		*ctx.font_scale = std::clamp(*ctx.font_scale - 0.1f, 0.5f, 3.0f);
		RescaleDock(*ctx.font_scale / old_scale);
	} else if (ImGui_IsChordJustPressed(ImGuiKey_Equal | ImGuiMod_Ctrl)) {
		float old_scale = *ctx.font_scale;
		*ctx.font_scale = std::clamp(*ctx.font_scale + 0.1f, 0.5f, 3.0f);
		RescaleDock(*ctx.font_scale / old_scale);
	} else if (ImGui_IsChordJustPressed(ImGuiKey_Minus)) {
		SetSpeedIndex(tmp_.speed_index + 1);
	} else if (ImGui_IsChordJustPressed(ImGuiKey_Equal)) {
		SetSpeedIndex(tmp_.speed_index - 1);
	} else if (ImGui_IsChordJustPressed(ImGuiKey_LeftArrow)) {
		if (step_control_.GetPauseState() == PauseState::kNormalPaused) {
			LoadHistory(ctx, sim_history_.GetIndex() - 1);
		}
	} else if (ImGui_IsChordJustPressed(ImGuiKey_RightArrow)) {
		if (step_control_.GetPauseState() == PauseState::kNormalPaused) {
			if (sim_history_.GetIndex() == 0) {
				RequestSingleStep(ctx);
			} else {
				LoadHistory(ctx, sim_history_.GetIndex() + 1);
			}
		}
	} else if (ImGui_IsChordJustPressed(ImGuiKey_Space)) {
		if (step_control_.GetPauseState() == PauseState::kUnpaused) {
			step_control_.SetPauseState(PauseState::kNormalPaused);
		} else {
			step_control_.SetPauseState(PauseState::kUnpaused);
		}
	} else if (ImGui_IsChordJustPressed(ImGuiKey_Backspace)) {
		ViewerReset(ctx);
	} else if (ImGui_IsChordJustPressed(ImGuiKey_Delete)) {
		// TODO: SpecDeleteElement(ctx.curr_element);
	} else if (ImGui_IsChordJustPressed(ImGuiKey_PageUp)) {
		SelectParentPerturb(model(), *ctx.perturb);
	} else if (ImGui_IsChordJustPressed(ImGuiKey_F1)) {
		ToggleWindow(ctx.help);
	} else if (ImGui_IsChordJustPressed(ImGuiKey_F2)) {
		ToggleWindow(ctx.info);
	} else if (ImGui_IsChordJustPressed(ImGuiKey_F3)) {
		// Cycle through profiler views.
		if (!ctx.profiler) {
			ctx.profiler           = true;
			ctx.profiler_show_iter = false;
		} else if (!ctx.profiler_show_iter) {
			ctx.profiler_show_iter = true;
		} else {
			ctx.profiler = false;
		}
	} else if (ImGui_IsChordJustPressed(ImGuiKey_F6)) {
		ctx.vis_options->frame = (ctx.vis_options->frame + 1) % mjNFRAME;
	} else if (ImGui_IsChordJustPressed(ImGuiKey_F7)) {
		ctx.vis_options->label = (ctx.vis_options->label + 1) % mjNLABEL;
	} else if (ImGui_IsChordJustPressed(ImGuiKey_F11)) {
		ctx.full_screen = !ctx.full_screen;
	} else if (ImGui_IsChordJustPressed(ImGuiKey_H)) {
		ToggleFlag(ctx.vis_options->flags[mjVIS_CONVEXHULL]);
	} else if (ImGui_IsChordJustPressed(ImGuiKey_X)) {
		ToggleFlag(ctx.vis_options->flags[mjVIS_TEXTURE]);
	} else if (ImGui_IsChordJustPressed(ImGuiKey_J)) {
		ToggleFlag(ctx.vis_options->flags[mjVIS_JOINT]);
	} else if (!is_freecam_wasd && ImGui_IsChordJustPressed(ImGuiKey_Q)) {
		ToggleFlag(ctx.vis_options->flags[mjVIS_CAMERA]);
	} else if (ImGui_IsChordJustPressed(ImGuiKey_U)) {
		ToggleFlag(ctx.vis_options->flags[mjVIS_ACTUATOR]);
	} else if (ImGui_IsChordJustPressed(ImGuiKey_Comma)) {
		ToggleFlag(ctx.vis_options->flags[mjVIS_ACTIVATION]);
	} else if (ImGui_IsChordJustPressed(ImGuiKey_Z)) {
		ToggleFlag(ctx.vis_options->flags[mjVIS_LIGHT]);
	} else if (ImGui_IsChordJustPressed(ImGuiKey_V)) {
		ToggleFlag(ctx.vis_options->flags[mjVIS_TENDON]);
	} else if (ImGui_IsChordJustPressed(ImGuiKey_Y)) {
		ToggleFlag(ctx.vis_options->flags[mjVIS_RANGEFINDER]);
	} else if (!is_freecam_wasd && ImGui_IsChordJustPressed(ImGuiKey_E)) {
		ToggleFlag(ctx.vis_options->flags[mjVIS_CONSTRAINT]);
	} else if (ImGui_IsChordJustPressed(ImGuiKey_I)) {
		ToggleFlag(ctx.vis_options->flags[mjVIS_INERTIA]);
	} else if (ImGui_IsChordJustPressed(ImGuiKey_Apostrophe)) {
		ToggleFlag(ctx.vis_options->flags[mjVIS_SCLINERTIA]);
	} else if (ImGui_IsChordJustPressed(ImGuiKey_B)) {
		ToggleFlag(ctx.vis_options->flags[mjVIS_PERTFORCE]);
	} else if (ImGui_IsChordJustPressed(ImGuiKey_O)) {
		ToggleFlag(ctx.vis_options->flags[mjVIS_PERTOBJ]);
	} else if (ImGui_IsChordJustPressed(ImGuiKey_C)) {
		ToggleFlag(ctx.vis_options->flags[mjVIS_CONTACTPOINT]);
	} else if (ImGui_IsChordJustPressed(ImGuiKey_N)) {
		ToggleFlag(ctx.vis_options->flags[mjVIS_ISLAND]);
	} else if (ImGui_IsChordJustPressed(ImGuiKey_F)) {
		ToggleFlag(ctx.vis_options->flags[mjVIS_CONTACTFORCE]);
	} else if (ImGui_IsChordJustPressed(ImGuiKey_P)) {
		ToggleFlag(ctx.vis_options->flags[mjVIS_CONTACTSPLIT]);
	} else if (ImGui_IsChordJustPressed(ImGuiKey_T)) {
		ToggleFlag(ctx.vis_options->flags[mjVIS_TRANSPARENT]);
	} else if (!is_freecam_wasd && ImGui_IsChordJustPressed(ImGuiKey_A)) {
		ToggleFlag(ctx.vis_options->flags[mjVIS_AUTOCONNECT]);
	} else if (ImGui_IsChordJustPressed(ImGuiKey_M)) {
		ToggleFlag(ctx.vis_options->flags[mjVIS_COM]);
	} else if (!is_freecam_wasd && ImGui_IsChordJustPressed(ImGuiKey_D)) {
		ToggleFlag(ctx.vis_options->flags[mjVIS_STATIC]);
	} else if (!is_freecam_wasd && ImGui_IsChordJustPressed(ImGuiKey_W)) {
		ToggleFlag(ctx.render_flags[mjRND_WIREFRAME]);
	} else if (ImGui_IsChordJustPressed(ImGuiKey_Semicolon)) {
		ToggleFlag(ctx.vis_options->flags[mjVIS_SKIN]);
	} else if (ImGui_IsChordJustPressed(ImGuiKey_GraveAccent)) {
		ToggleFlag(ctx.vis_options->flags[mjVIS_BODYBVH]);
	} else if (ImGui_IsChordJustPressed(ImGuiKey_Backslash)) {
		ToggleFlag(ctx.vis_options->flags[mjVIS_MESHBVH]);
	} else if (ImGui_IsChordJustPressed(ImGuiKey_0 | ImGuiMod_Shift)) {
		ToggleFlag(ctx.vis_options->sitegroup[0]);
	} else if (ImGui_IsChordJustPressed(ImGuiKey_1 | ImGuiMod_Shift)) {
		ToggleFlag(ctx.vis_options->sitegroup[1]);
	} else if (ImGui_IsChordJustPressed(ImGuiKey_2 | ImGuiMod_Shift)) {
		ToggleFlag(ctx.vis_options->sitegroup[2]);
	} else if (ImGui_IsChordJustPressed(ImGuiKey_3 | ImGuiMod_Shift)) {
		ToggleFlag(ctx.vis_options->sitegroup[3]);
	} else if (ImGui_IsChordJustPressed(ImGuiKey_4 | ImGuiMod_Shift)) {
		ToggleFlag(ctx.vis_options->sitegroup[4]);
	} else if (ImGui_IsChordJustPressed(ImGuiKey_5 | ImGuiMod_Shift)) {
		ToggleFlag(ctx.vis_options->sitegroup[5]);
	} else if (ImGui_IsChordJustPressed(ImGuiKey_0)) {
		ToggleFlag(ctx.vis_options->geomgroup[0]);
	} else if (ImGui_IsChordJustPressed(ImGuiKey_1)) {
		ToggleFlag(ctx.vis_options->geomgroup[1]);
	} else if (ImGui_IsChordJustPressed(ImGuiKey_2)) {
		ToggleFlag(ctx.vis_options->geomgroup[2]);
	} else if (ImGui_IsChordJustPressed(ImGuiKey_3)) {
		ToggleFlag(ctx.vis_options->geomgroup[3]);
	} else if (ImGui_IsChordJustPressed(ImGuiKey_4)) {
		ToggleFlag(ctx.vis_options->geomgroup[4]);
	} else if (ImGui_IsChordJustPressed(ImGuiKey_5)) {
		ToggleFlag(ctx.vis_options->geomgroup[5]);
	} else if (has_model() && ImGui_IsChordJustPressed(ImGuiKey_Escape)) {
		ctx.camera_idx = SetCamera(model(), ctx.camera, kTumbleCameraIdx);
	} else if (has_model() && ImGui_IsChordJustPressed(ImGuiKey_LeftBracket)) {
		ctx.camera_idx = SetCamera(model(), ctx.camera, ctx.camera_idx - 1);
	} else if (has_model() && ImGui_IsChordJustPressed(ImGuiKey_RightBracket)) {
		ctx.camera_idx = SetCamera(model(), ctx.camera, ctx.camera_idx + 1);
	} else if ((!is_freecam_wasd || ctx.client_moves_camera ||
	            !MoveCameraWithKeys(model(), ctx.camera, ReadImGuiCameraInput(), &ctx.cam_speed)) &&
	           IsNative(ctx)) {
		// Unless WASD/QE flew the fly camera, offer the keys to plugins. Key
		// handlers act on the host, so only the native viewer reaches them.
		ForEachPlugin<KeyHandlerPlugin>([&](auto *plugin) {
			if (plugin->key_chord && plugin->on_key_pressed) {
				if (ImGui_IsChordJustPressed(plugin->key_chord)) {
					plugin->on_key_pressed(plugin);
				}
			}
		});
	}
}

void App::LoadSettings()
{
	if (!ini_path_.empty()) {
		std::string settings = LoadText(ini_path_);
		if (!settings.empty()) {
			ui_.FromDict(ReadIniSection(settings, "[Studio][UX]"));
			ImGui::LoadIniSettingsFromMemory(settings.data(), settings.size());

			KeyValues plugin_names = ReadIniSection(settings, "[Studio][Plugins]");
			ForEachPlugin<GuiPlugin>([&](auto *plugin) {
				auto it = plugin_names.find(plugin->name);
				if (it != plugin_names.end()) {
					plugin->active = std::stoi(it->second) != 0;
				}
			});

			// Applied later: the owning windows do not exist until first submitted.
			window_state_storage_ = ReadIniSection(settings, "[Studio][WindowStateStorage]");
		}
	}
}

// Key for one entry in state storage; the window name locates its owner on
// load.
static std::string WindowStateStorageKey(const char *window_name, ImGuiID id)
{
	char id_str[16];
	std::snprintf(id_str, sizeof(id_str), "%08X", id);
	return std::string(window_name) + "/" + id_str;
}

void App::ApplyWindowStateStorage()
{
	for (auto it = window_state_storage_.begin(); it != window_state_storage_.end();) {
		const std::string::size_type sep = it->first.rfind('/');
		if (sep == std::string::npos) {
			it = window_state_storage_.erase(it);
			continue;
		}
		// Child windows are "<parent>/<child>_<id>": id follows the last '/'.
		ImGuiWindow *window = ImGui::FindWindowByName(it->first.substr(0, sep).c_str());
		if (window == nullptr) {
			++it; // Window not submitted yet; try again next frame.
			continue;
		}
		// Windows that opt out of saved settings may keep non-boolean state in their storage.
		if (window->Flags & ImGuiWindowFlags_NoSavedSettings) {
			it = window_state_storage_.erase(it);
			continue;
		}
		const ImGuiID id = std::strtoul(it->first.c_str() + sep + 1, nullptr, 16);
		window->StateStorage.SetInt(id, std::stoi(it->second) != 0);
		it = window_state_storage_.erase(it);
	}
}

void App::SaveSettings()
{
	if (!ini_path_.empty()) {
		std::string settings = ImGui::SaveIniSettingsToMemory();
		if (window_) {
			ui_.window_width  = window_->GetWidth();
			ui_.window_height = window_->GetHeight();
		}
		AppendIniSection(settings, "[Studio][UX]", ui_.ToDict());

		KeyValues plugin_names;
		ForEachPlugin<GuiPlugin>([&](auto *plugin) { plugin_names[plugin->name] = std::to_string((int)plugin->active); });
		AppendIniSection(settings, "[Studio][Plugins]", plugin_names);

		// Pending entries first, so state for windows never opened this session is
		// not dropped, then let the live windows override. Merge into a local copy:
		// window_state_storage_ must stay pending-only, or a stale value could
		// re-apply over a newer toggle.
		KeyValues window_state_storage = window_state_storage_;
		ImGuiContext &g                = *ImGui::GetCurrentContext();
		for (ImGuiWindow *window : g.Windows) {
			if (window->Flags & ImGuiWindowFlags_NoSavedSettings) {
				continue;
			}
			for (const ImGuiStoragePair &pair : window->StateStorage.Data) {
				window_state_storage[WindowStateStorageKey(window->Name, pair.key)] = std::to_string(pair.val_i);
			}
		}
		AppendIniSection(settings, "[Studio][WindowStateStorage]", window_state_storage);

		SaveText(settings, ini_path_);
	}
}

void App::SetSpeedIndex(int idx)
{
	::mujoco::studio::SetSpeedIndex(&step_control_, tmp_.speed_index, idx);
}

bool App::NativeUiContextsCurrent() const
{
	return window_ != nullptr && ImGui::GetCurrentContext() == window_->GetImGuiContext() &&
	       implot_context_ != nullptr && ImPlot::GetCurrentContext() == implot_context_;
}

float App::NativeWindowContentHeight(const char *name) const
{
	if (!NativeUiContextsCurrent()) {
		return 0.0f;
	}
	const ImGuiWindow *window = ImGui::FindWindowByName(name);
	return window ? window->ContentSize.y : 0.0f;
}

float App::CurrentWindowContentHeight(const char *name) const
{
	const ImGuiWindow *window = ImGui::FindWindowByName(name);
	return window ? window->ContentSize.y : 0.0f;
}

float App::AspectRatio(const ViewerUiContext &ctx) const
{
	if (IsNative(ctx)) {
		return window_->GetAspectRatio();
	}
	const ImVec2 size = ImGui::GetIO().DisplaySize;
	return size.y > 0.0f ? size.x / size.y : 1.0f;
}

void App::ResetForModelChange(ViewerUiContext &ctx)
{
	if (IsNative(ctx) || ctx.model_change == model_change_) {
		return;
	}
	ctx.model_change = model_change_;
	ctx.curr_element = nullptr;
	ResetPerturbForModelChange(ctx.perturb);
	if (!has_model()) {
		return;
	}
	const mjModel *m        = model();
	const mjvCamera &cam    = *ctx.camera;
	const bool camera_stale = (cam.type == mjCAMERA_FIXED && (cam.fixedcamid < 0 || cam.fixedcamid >= m->ncam)) ||
	                          (cam.type == mjCAMERA_TRACKING && (cam.trackbodyid < 0 || cam.trackbodyid >= m->nbody));
	if (ctx.camera_reset == camera_reset_ && !camera_stale) {
		return;
	}
	ctx.camera_reset    = camera_reset_;
	ctx.camera_idx      = kTumbleCameraIdx;
	const int model_cam = m->vis.global.cameraid;
	if (model_cam >= 0 && model_cam < m->ncam) {
		ctx.camera_idx = SetCamera(m, ctx.camera, model_cam);
	} else {
		mjv_defaultFreeCamera(m, ctx.camera);
	}
}

void App::BuildGui()
{
	std::unique_lock<std::mutex> lock(physics_mutex_);
	BuildUi(native_ui_context_);
}

void App::BuildWebFrame(ViewerUiContext &ctx)
{
	if (IsNative(ctx)) {
		throw std::logic_error("BuildWebFrame needs a Web viewer context");
	}
	if (NativeUiContextsCurrent()) {
		throw std::logic_error("BuildWebFrame needs the Web viewer's Dear ImGui context current");
	}
	std::unique_lock<std::mutex> lock(physics_mutex_);
	ResetForModelChange(ctx);
	HandleMouseEvents(ctx);
	HandleKeyboardEvents(ctx);
	BuildUi(ctx);
}

void App::BuildUi(ViewerUiContext &ctx)
{
	const bool native = IsNative(ctx);
	if (ctx.full_screen) {
		return;
	}
	// Asked once per frame, after the full-screen early return (a hidden UI asks the host nothing): the GuiPlugin and
	// SpecEditor windows follow the viewer's role as it is now.
	const bool host_tooling = native || IsActiveWeb(ctx);

	if (!ctx.style_editor) {
		SetupTheme(*ctx.theme);
	}

	ImGui::GetIO().FontGlobalScale = *ctx.font_scale;

	const ImVec4 workspace_rect = ConfigureDockingLayout(ctx.toolbar, ctx.status_bar);

	// Place charts in bottom right corner of the workspace.
	const ImVec2 chart_size(250, 500);
	const ImVec2 chart_pos(workspace_rect.x + workspace_rect.z - chart_size.x,
	                       workspace_rect.y + workspace_rect.w - chart_size.y);

	MainMenuGui(ctx);

	if (ctx.toolbar) {
		if (ImGui::Begin("ToolBar")) {
			ToolBarGui(ctx);
		}
		ImGui::End();
	}

	if (ctx.status_bar) {
		ScopedStyle style;
		style.Var(ImGuiStyleVar_CellPadding, ImVec2(0, 0));
		style.Var(ImGuiStyleVar_FramePadding, ImVec2(0, 0));
		style.Var(ImGuiStyleVar_WindowPadding, ImVec2(0, 0));
		if (ImGui::Begin("StatusBar")) {
			StatusBarGui(ctx);
		}
		ImGui::End();
	}

	if (ctx.options_panel) {
		if (ImGui::Begin("Options", &ctx.options_panel)) {
			ModelOptionsGui(ctx);
		}
		ImGui::End();
	}

	if (ctx.inspector_panel) {
		if (ImGui::Begin("Explorer", &ctx.inspector_panel)) {
			SpecExplorerGui(ctx);
		}
		ImGui::End();

		if (ImGui::Begin("Inspector", &ctx.inspector_panel)) {
			DataInspectorGui(ctx);
		}
		ImGui::End();
	}

	// The same SpecEditor window for the native viewer and an Active Web viewer; SpecEditorGui uses that viewer's guard.
	if (host_tooling && ctx.editor_panel) {
		if (ImGui::Begin("Editor (\xEF\x83\x83)", &ctx.editor_panel)) {
			SpecEditorGui(ctx);
		}
		ImGui::End();
	}

	if (ctx.profiler) {
		if (ImGui::Begin("Profiler", &ctx.profiler, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse)) {
			ProfilerGui(model(), data(), &profiler_, ctx.profiler_show_iter);
		}
		ImGui::End();
	}

	if (ctx.console) {
		if (ImGui::Begin("Console", &ctx.console)) {
			Console::Get().WindowGui(/*host_controls=*/native);
		} else if (ImGui::IsWindowCollapsed()) {
			ImGui::SetWindowCollapsed(false);
			ctx.console = false;
		}
		ImGui::End();
	}

	if (!renderer_) {
		// A persisted PiP setting cannot draw without a render backend.
		tmp_.picture_in_picture = false;
	}
	if (native && tmp_.picture_in_picture) {
		if (ImGui::Begin("Picture-in-Picture", &tmp_.picture_in_picture)) {
			auto render_cb = [this](const PipState &pip, int width, int height) {
				mjtByte *flags         = render_flags_;
				const int prev_depth   = flags[mjRND_DEPTH];
				const int prev_segment = flags[mjRND_SEGMENT];
				flags[mjRND_DEPTH]     = (pip.mode == PipState::Depth) ? 1 : 0;
				flags[mjRND_SEGMENT]   = (pip.mode == PipState::Segmentation) ? 1 : 0;

				mjvCamera camera;
				mjv_defaultCamera(&camera);
				camera.type       = mjCAMERA_FIXED;
				camera.fixedcamid = pip.camera;

				auto output = RenderToTexture(&camera, width, height);
				int id      = imgui_bridge_->UploadImage(pip.texture, output, width, height);

				flags[mjRND_DEPTH]   = prev_depth;
				flags[mjRND_SEGMENT] = prev_segment;
				return id;
			};

			PipGui(model(), window_->GetAspectRatio(), render_cb, &tmp_.pips);
		}
		ImGui::End();
	}

	if (ctx.help) {
		ScopedStyle style;
		style.Var(ImGuiStyleVar_Alpha, 0.8f);
		ImGui::SetNextWindowPos(ImVec2(workspace_rect.x, workspace_rect.y), ImGuiCond_Appearing);
		ImGui::SetNextWindowSize(ImVec2(0, 0), ImGuiCond_Appearing);
		if (ImGui::Begin("Help", &ctx.help, ImGuiWindowFlags_AlwaysAutoResize)) {
			ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(2.0f, 5.0f));
			HelpGui();
			ImGui::PopStyleVar();
		}
		ImGui::End();
	}

	if (!load_error_.empty()) {
		const float scale               = ImGui::GetWindowDpiScale();
		const float max_line_width      = ImGui::CalcTextSize(load_error_.c_str()).x;
		const float padding             = 30.0f * scale;
		const float max_workspace_width = std::max(0.0f, workspace_rect.z - 20.0f);
		const float min_target_width    = std::min(350.0f * scale, max_workspace_width);
		const float target_width        = std::clamp(max_line_width + padding, min_target_width, max_workspace_width);

		if (BeginOverlay("WarningOverlay", OverlayPos::kBottom, workspace_rect, target_width, 0.8f)) {
			const bool is_dark = ImGui::GetStyle().Colors[ImGuiCol_WindowBg].x < 0.5f;
			if (!model_holder_->warning().empty()) {
				const ImVec4 warning_color = is_dark ? ImVec4(1.0f, 0.8f, 0.2f, 1.0f) : ImVec4(0.7f, 0.45f, 0.0f, 1.0f);
				ImGui::TextColored(warning_color, "Warning:");
			} else {
				const ImVec4 error_color = is_dark ? ImVec4(1.0f, 0.4f, 0.4f, 1.0f) : ImVec4(0.8f, 0.1f, 0.1f, 1.0f);
				ImGui::TextColored(error_color, "Compiler Error:");
			}
			ImGui::Separator();
			if (max_line_width + padding > max_workspace_width) {
				ImGui::PushTextWrapPos(max_workspace_width - padding);
				ImGui::TextUnformatted(load_error_.c_str());
				ImGui::PopTextWrapPos();
			} else {
				ImGui::TextUnformatted(load_error_.c_str());
			}
		}
		EndOverlay();
	}

	if (ctx.info) {
		const float scale = ImGui::GetWindowDpiScale();
		if (BeginOverlay("Info", OverlayPos::kBottomLeft, workspace_rect, 180.0f * scale)) {
			InfoGui(model(), data(), step_control_.GetPauseState() == PauseState::kNormalPaused, fps_,
			        renderer_ ? renderer_->GetGpuFrameMs() : 0.0f, timer_prev_.data());
		}
		EndOverlay();
	}
	// The native Info overlay's timers.
	if (native && has_data()) {
		std::copy_n(data()->timer, mjNTIMER, timer_prev_.begin());
	}

	// pause overlay
	if (ctx.info && has_model() && step_control_.GetPauseState() == PauseState::kNormalPaused) {
		TextOverlay("Pause", OverlayPos::kTop, workspace_rect, "PAUSE", ImVec4(0, 0, 0, 0), 3.0f);
	}

	// realtime factor overlay
	if (has_model() && step_control_.GetPauseState() == PauseState::kUnpaused) {
		const float desired  = step_control_.GetSpeed();
		const float measured = step_control_.GetSpeedMeasured();
		const bool unbound   = std::isinf(desired);
		if (unbound || desired != 100.0f || mju_abs(measured - desired) > 0.1f * desired) {
			char rtlabel[30];
			if (unbound) {
				const float avg = UnboundMeasuredSpeedPercent(step_control_);
				if (avg > 0.f) {
					std::snprintf(rtlabel, sizeof(rtlabel), "~%.0f%%", avg);
				} else {
					std::snprintf(rtlabel, sizeof(rtlabel), "unbound");
				}
			} else {
				bool misaligned = mju_abs(measured - desired) > 0.1f * desired;
				if (misaligned) {
					std::snprintf(rtlabel, sizeof(rtlabel), "%g%% (%-4.1f%%)", desired, measured);
				} else {
					std::snprintf(rtlabel, sizeof(rtlabel), "%g%%", desired);
				}
			}
			TextOverlay("Realtime", OverlayPos::kTopLeft, workspace_rect, rtlabel, ImVec4(0, 0, 0, 0), 2.0f);
		}
	}

	// XYZ view gizmo.
	if (ctx.view_gizmo && has_model() && has_data()) {
		ViewGizmoGui(model(), data(), *ctx.camera, ctx.camera_idx, ctx.view_gizmo_animation, workspace_rect);
	}

	// Display a drag-and-drop message if no model is loaded.
	if (model_kind_ == kEmptyModel) {
#ifndef __EMSCRIPTEN__
		const char *text = "Load model file or drag-and-drop model file here.";

		const float width  = native ? window_->GetWidth() * ImGui::GetWindowDpiScale() : ImGui::GetIO().DisplaySize.x;
		const float height = native ? window_->GetHeight() * ImGui::GetWindowDpiScale() : ImGui::GetIO().DisplaySize.y;
		const ImVec2 text_size = ImGui::CalcTextSize(text);

		ImGui::SetNextWindowPos(ImVec2((width - text_size.x) / 2, height / 2), ImGuiCond_Always);
		ImGui::SetNextWindowSize(ImVec2(text_size.x + 10, text_size.y + 10), ImGuiCond_Always);
		const ImGuiWindowFlags kOverlayFlags = ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoBackground |
		                                       ImGuiWindowFlags_NoInputs | ImGuiWindowFlags_NoDocking;
		if (ImGui::Begin("##Overlay", 0, kOverlayFlags)) {
			ScopedStyle style;
			style.Color(ImGuiCol_Text, ImVec4(1, 1, 1, 1));
			ImGui::Text("%s", text);
		}
		ImGui::End();
#endif // !__EMSCRIPTEN__
	}

	if (native) {
		FileDialogGui(ctx);
	}

	if (ctx.imgui_demo) {
		ImGui::ShowDemoWindow();
	}
	if (ctx.implot_demo) {
		ImPlot::ShowDemoWindow();
	}
	if (ctx.style_editor) {
		if (ImGui::Begin("Style Editor", &ctx.style_editor)) {
			ImGui::ShowStyleEditor();
		}
		ImGui::End();
	}

	// The Filament scene editor and GuiPlugins act on the host process: the native viewer, and a Web viewer only
	// while it is Active. A Passive Web viewer never sees them.
	if (host_tooling) {
		HostOnlyGui(native);
	}

	MaybeSaveSettings(ctx);
}

void App::HostOnlyGui(bool native)
{
	// Menu items live in MainMenuGui's single Plugins menu. Opening BeginMainMenuBar
	// here created duplicate top-level Plugins menus (and a second Filament entry
	// beside the registered GuiPlugin).
	ForEachPlugin<GuiPlugin>([](auto *plugin) {
		if (!plugin->update || !plugin->active) {
			return;
		}
		if (ImGui::Begin(plugin->name, &plugin->active)) {
			plugin->update(plugin);
		}
		ImGui::End();
	});

	// This frame's windows are submitted, so pending state storage can be
	// restored. Must precede the settings save that follows this call, which
	// would otherwise write the defaults. That storage comes from the host's
	// settings file and belongs to the native windows: a Web frame leaves it be.
	if (native) {
		ApplyWindowStateStorage();
	}
}

void App::ModelOptionsGui(ViewerUiContext &ctx)
{
	const float min_width               = GetExpectedLabelWidth();
	const ImGuiChildFlags child_flags   = ImGuiChildFlags_AutoResizeY | ImGuiChildFlags_AlwaysAutoResize;
	const ImGuiTreeNodeFlags node_flags = ImGuiTreeNodeFlags_SpanAvailWidth | ImGuiTreeNodeFlags_Framed;

	const SimulationGuiContext sim_ctx = {
		.model        = model(),
		.data         = data(),
		.step_control = &step_control_,
		.timeline     = &timeline_,
		.speed_index  = &tmp_.speed_index,
		.key_idx      = tmp_.key_idx,
		.nthread      = ui_.nthread,
		.reset        = [this, &ctx] { ViewerReset(ctx); },
		.reload                         = [this, &ctx] { RequestModelReload(ctx); },
		.align =
		    [this, &ctx] {
		       const int cam_id         = model()->vis.global.cameraid;
		       if (cam_id >= 0 && cam_id < model()->ncam) {
			       ctx.camera_idx = SetCamera(model(), ctx.camera, cam_id);
		       } else {
			       mjv_defaultFreeCamera(model(), ctx.camera);
		       }
		    },
		.save_keyframe                  = [this, &ctx] { SaveKeyframeIfAllowed(ctx.may_mutate, model(), data(), tmp_.key_idx); },
		.select_keyframe                = [this, &ctx](int key) { SelectKeyframe(ctx, key); },
		.set_thread_count               = [this, &ctx](int nthread) { SetThreadCount(ctx, nthread); },
		.single_step                    = [this, &ctx] { RequestSingleStep(ctx); },
	};
	SimulationGui(sim_ctx);
	ApplyTimelineScrub(ctx);

	ImGui::BeginChild("PhysicsGui", { 0, 0 }, child_flags);
	if (SectionHeader("Physics", node_flags, 0.65f)) {
		ImGui::BeginDisabled(!MutationAllowed(ctx.may_mutate));
		GuardSharedModelWrites(ctx.may_mutate, model(), spec(), [&] { PhysicsGui(model(), spec(), min_width); });
		ImGui::EndDisabled();
		ImGui::TreePop();
	}
	ImGui::EndChild();

	ImGui::BeginChild("RenderingGui", { 0, 0 }, child_flags);
	if (SectionHeader("Rendering", node_flags, 0.65f)) {
		ImGui::PushID("RenderingSection");

		// Compute combo width so labels align on the right.
		char frame_label_tmp[32];
		std::snprintf(frame_label_tmp, sizeof(frame_label_tmp), " %s  Camera", ICON_FA_CAMERA);
		const float combo_w = -ImGui::CalcTextSize(frame_label_tmp).x - ImGui::GetStyle().ItemInnerSpacing.x;

		// Camera selector.
		{
			std::string cam_name = GetCameraName(model(), *ctx.camera, ctx.camera_idx);

			char camera_text[32];
			std::snprintf(camera_text, sizeof(camera_text), "%s  Camera", ICON_FA_CAMERA);

			ImGui::SetNextItemWidth(combo_w);
			if (ImGui::BeginCombo(camera_text, cam_name.c_str())) {
				auto select = [&](int idx) {
					std::string name = GetCameraName(model(), *ctx.camera, idx);
					if (ImGui::Selectable(name.c_str(), (ctx.camera_idx == idx))) {
						ctx.camera_idx = SetCamera(model(), ctx.camera, idx);
					}
				};
				select(kTumbleCameraIdx);
				select(kFreeCameraIdx);
				select(kTrackingCameraIdx);
				for (int c = 0; c < model()->ncam; c++) {
					select(c);
				}
				ImGui::EndCombo();
			}
		}

		// Label and frame live in the shared vis options that Active /state follows: Active-only.
		ImGui::BeginDisabled(!MutationAllowed(ctx.may_mutate));

		// Label selector.
		{
			char label_text[32];
			std::snprintf(label_text, sizeof(label_text), "%s  Label", ICON_FA_COMMENT);
			ImGui::SetNextItemWidth(combo_w);
			if (ImGui::BeginCombo(label_text, mjLABELSTRING[ctx.vis_options->label])) {
				for (int n = 0; n < mjNLABEL; n++) {
					if (ImGui::Selectable(mjLABELSTRING[n], (ctx.vis_options->label == n))) {
						ctx.vis_options->label = n;
					}
				}
				ImGui::EndCombo();
			}
		}

		// Frame selector.
		{
			char frame_text[32];
			std::snprintf(frame_text, sizeof(frame_text), "%s  Frame", ICON_FA_ARROWS);
			ImGui::SetNextItemWidth(combo_w);
			if (ImGui::BeginCombo(frame_text, mjFRAMESTRING[ctx.vis_options->frame])) {
				for (int n = 0; n < mjNFRAME; n++) {
					if (ImGui::Selectable(mjFRAMESTRING[n], (ctx.vis_options->frame == n))) {
						ctx.vis_options->frame = n;
					}
				}
				ImGui::EndCombo();
			}
		}
		ImGui::EndDisabled();

		// Copy camera button.
		{
			char copy_cam_label[48];
			std::snprintf(copy_cam_label, sizeof(copy_cam_label), "%s  Copy Camera", ICON_FA_COPY);
			if (ImGui::Button(copy_cam_label)) {
				std::string camera_string = CameraToString(data(), ctx.camera);
				MaybeSaveToClipboard(camera_string);
			}
			ImGui::SetItemTooltip("%s", "Copy the current camera pose as an MJCF XML string");
		}

		ImGui::Spacing();
		ImGui::Separator();
		ImGui::Spacing();

		ImGui::PopID();

		ImGui::BeginDisabled(!MutationAllowed(ctx.may_mutate));
		RenderingGui(model(), ctx.vis_options, ctx.render_flags, min_width);
		ImGui::EndDisabled();
		ImGui::TreePop();
	}
	ImGui::EndChild();

	ImGui::BeginChild("GroupsGui", { 0, 0 }, child_flags);
	if (SectionHeader("Visibility Groups", node_flags, 0.65f)) {
		ImGui::BeginDisabled(!MutationAllowed(ctx.may_mutate));
		GroupsGui(model(), ctx.vis_options, min_width);
		ImGui::EndDisabled();
		ImGui::TreePop();
	}
	ImGui::EndChild();

	ImGui::BeginChild("VisualizationGui", { 0, 0 }, child_flags);
	if (SectionHeader("Visualization", node_flags, 0.65f)) {
		ImGui::BeginDisabled(!MutationAllowed(ctx.may_mutate));
		GuardSharedModelWrites(ctx.may_mutate, model(), nullptr,
		                       [&] { VisualizationGui(model(), ctx.vis_options, ctx.camera, min_width); });
		ImGui::EndDisabled();
		ImGui::TreePop();
	}
	ImGui::EndChild();
}

void App::DataInspectorGui(ViewerUiContext &ctx)
{
	if (!has_data()) {
		ImGui::Text("No mjData loaded.");
		return;
	}

	const float min_width               = GetExpectedLabelWidth();
	const ImGuiChildFlags child_flags   = ImGuiChildFlags_AutoResizeY | ImGuiChildFlags_AlwaysAutoResize;
	const ImGuiTreeNodeFlags node_flags = ImGuiTreeNodeFlags_SpanAvailWidth | ImGuiTreeNodeFlags_Framed;

	ImGui::BeginChild("JointsGui", { 0, 0 }, child_flags);
	if (SectionHeader("Joints", node_flags, 0.65f)) {
		ImGui::BeginDisabled(!MutationAllowed(ctx.may_mutate));
		GuardSharedDataWrites(ctx.may_mutate, model(), data(), [&] { JointsGui(model(), data(), ctx.vis_options); });
		ImGui::EndDisabled();
		ImGui::TreePop();
	}
	ImGui::EndChild();

	ImGui::BeginChild("ControlsGui", { 0, 0 }, child_flags);
	if (SectionHeader("Controls", node_flags, 0.65f)) {
		ImGui::BeginDisabled(!MutationAllowed(ctx.may_mutate));
		GuardSharedDataWrites(ctx.may_mutate, model(), data(), [&] {
			float scale, rate;
			step_control_.GetNoiseParameters(scale, rate);
			NoiseGui(&step_control_);
			if (!MutationAllowed(ctx.may_mutate)) {
				step_control_.SetNoiseParameters(scale, rate);
			}
			ImGui::Separator();

			ControlsGui(model(), data(), ctx.vis_options);
		});
		ImGui::EndDisabled();
		ImGui::TreePop();
	}
	ImGui::EndChild();

	ImGui::BeginChild("SensorGui", { 0, 0 }, child_flags);
	if (SectionHeader("Sensor", node_flags, 0.65f)) {
		SensorGui(model(), data());
		ImGui::TreePop();
	}
	ImGui::EndChild();

	ImGui::BeginChild("WatchGui", { 0, 0 }, child_flags);
	if (SectionHeader("Watch", node_flags, 0.65f)) {
		WatchGui(model(), data(), ctx.watch_field, sizeof(ctx.watch_field), ctx.watch_index);
		ImGui::TreePop();
	}
	ImGui::EndChild();

	ImGui::BeginChild("StateGui", { 0, 0 }, child_flags);
	if (SectionHeader("State", node_flags, 0.65f)) {
		ImGui::BeginDisabled(!MutationAllowed(ctx.may_mutate));
		GuardSharedDataWrites(ctx.may_mutate, model(), data(),
		                      [&] { StateGui(model(), data(), ctx.state, ctx.state_sig, min_width); });
		ImGui::EndDisabled();
		ImGui::TreePop();
	}
	ImGui::EndChild();
}

void App::SpecExplorerGui(ViewerUiContext &ctx)
{
	if (!EnsureLiveSpec()) {
		ImGui::Text("No mjSpec loaded.");
		if (live_spec_failed_change_ == model_change_ && !live_spec_error_.empty()) {
			ImGui::TextWrapped("%s", live_spec_error_.c_str());
		}
		return;
	}

	// Initialize the split height.
	const ImVec2 region = ImGui::GetContentRegionAvail();
	if (region.y > 60.0f) {
		if (ctx.explorer_split < 0) {
			ctx.explorer_split = region.y * 0.7f;
		}
		ctx.explorer_split = std::clamp(ctx.explorer_split, 20.0f, region.y - 40.0f);
	}

	mjsElement *element = ctx.curr_element;
	bool open           = element != nullptr;
	if (ImGui_BeginHSplit("SpecExplorerTree", &ctx.explorer_split, &open)) {
		SpecTreeGui(&element, spec());

		if (element != ctx.curr_element) {
			ctx.curr_element = element;

			// A different element was selected, so select it for perturb.
			if (element) {
				open                 = true;
				const int element_id = mjs_getId(element);
				if (element->elemtype == mjOBJ_BODY && IsElementInModel(model(), element) &&
				    ctx.perturb->select != element_id) {
					mjv_defaultPerturb(ctx.perturb);
					ctx.perturb->select = element_id;
				}
			}
		}

		if (ImGui_HSplit("SpecExplorerProperties", &ctx.explorer_split, &open)) {
			ImGui::Text("%s", mju_type2Str(ctx.curr_element->elemtype));
			ImGui::SameLine();
			ImGui::Text("(%d)", mjs_getId(ctx.curr_element));
			ImGui::SameLine(ImGui::GetContentRegionAvail().x - 100.0f);

			auto mode_button = [&](const char *label, const char *tooltip, SpecPropertiesMode mode) {
				ScopedStyle style;
				style.Var(ImGuiStyleVar_FramePadding, ImVec2(0, 0));
				if (ctx.spec_prop_mode == mode) {
					style.Color(ImGuiCol_Button, ImGuiCol_ButtonActive);
				}
				if (ImGui::Button(label, ImVec2(24.0f, 20.0f))) {
					ctx.spec_prop_mode = mode;
				}
				ImGui::SetItemTooltip("%s", tooltip);
			};

			mode_button("S", "Spec", SpecPropertiesMode::kSpec);
			ImGui::SameLine();
			mode_button("M", "Model", SpecPropertiesMode::kModel);
			ImGui::SameLine();
			mode_button("D", "Data", SpecPropertiesMode::kData);

			ImGui::Separator();

			if (ctx.spec_prop_mode == SpecPropertiesMode::kSpec) {
				ElementSpecGui(element);
			} else if (ctx.spec_prop_mode == SpecPropertiesMode::kModel) {
				ElementModelGui(model(), ctx.curr_element);
			} else {
				ElementDataGui(model(), data(), ctx.curr_element);
			}
		}
		if (!open) {
			ctx.curr_element = nullptr;
		}
	}
	ImGui_EndHSplit(open);
}

void App::SpecEditorGui(ViewerUiContext &ctx)
{
	// Commits are Active-only points of the shared SpecEditor: ask the guard of the viewer drawing it, then hand the
	// native viewer's guard back so no other caller inherits this viewer's lease.
	spec_editor_.SetMutationGuard(ctx.may_mutate);
	struct RestoreGuard
	{
		SpecEditor &editor;
		MutationGuard guard;
		~RestoreGuard() { editor.SetMutationGuard(std::move(guard)); }
	} restore{ spec_editor_, may_mutate_ };
	// Host loads often arrive as .mjb (no mjSpec); the host may supply one. Without it the editor must bail:
	// expanding Body Tree called mjs_firstElement(nullptr) and SIGSEGV'd.
	EnsureLiveSpec();
	if (spec_editor_.GetActiveSpec() == nullptr) {
		ImGui::Text("No mjSpec loaded.");
		if (live_spec_failed_change_ == model_change_ && !live_spec_error_.empty()) {
			ImGui::TextWrapped("%s", live_spec_error_.c_str());
		} else {
			ImGui::TextWrapped("SpecEditor needs a model loaded from MJCF/URDF with a live Spec, not a compiled .mjb.");
		}
		return;
	}

	if (ImGui::BeginChild("SpecEditor", ImVec2(-1, 36))) {
		if (ImGui::BeginTable("##SpecEditorHeader", 3)) {
			ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthFixed, 50.0f);
			ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthStretch);
			ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthFixed, 30.0f);

			ImGui::TableNextColumn();
			ImGui::BeginDisabled(!spec_editor_.CanUndo());
			if (ImGui::Button(ICON_UNDO_SPEC)) {
				spec_editor_.Undo();
			}
			ImGui::EndDisabled();
			ImGui::SameLine();
			ImGui::BeginDisabled(!spec_editor_.CanRedo());
			if (ImGui::Button(ICON_REDO_SPEC)) {
				spec_editor_.Redo();
			}
			ImGui::EndDisabled();

			ImGui::TableNextColumn();
			bool is_dark          = ImGui::GetStyle().Colors[ImGuiCol_WindowBg].x < 0.5f;
			ImColor compile_green = is_dark ? ImColor(40, 125, 60, 255) : ImColor(40, 180, 40, 255);
			ImGui::PushStyleColor(ImGuiCol_Button, compile_green.Value);
			ImGui::BeginDisabled(!MutationAllowed(ctx.may_mutate));
			if (ImGui::Button("Compile and Reload", ImVec2(-1, 0))) {
				// Local spec staging is allowed for anyone; only the compile into the shared sim needs the lease,
				// asked again when the request is applied.
				RequestRecompile(ctx);
			}
			ImGui::EndDisabled();
			ImGui::PopStyleColor();

			ImGui::TableNextColumn();
			// ImGui ≥1.92.6: literal 0 no longer means left-click for popup helpers.
			if (ImGui::Button(" + ")) {
				ImGui::OpenPopup("SpecAddElement");
			}
			if (ImGui::BeginPopup("SpecAddElement")) {
				auto option = [&](const char *label, mjtObj type) {
					if (ImGui::Selectable(label)) {
						mjsElement *element = spec_editor_.AddElement(type);
						spec_editor_.SetActiveElement(element);
					}
				};

				option("Actuator", mjOBJ_ACTUATOR);
				option("Equality", mjOBJ_EQUALITY);
				option("Exclude", mjOBJ_EXCLUDE);
				option("Flex", mjOBJ_FLEX);
				option("Height Field", mjOBJ_HFIELD);
				option("Key", mjOBJ_KEY);
				option("Material", mjOBJ_MATERIAL);
				option("Mesh", mjOBJ_MESH);
				option("Numeric", mjOBJ_NUMERIC);
				option("Pair", mjOBJ_PAIR);
				option("Sensor", mjOBJ_SENSOR);
				option("Skin", mjOBJ_SKIN);
				option("Tendon", mjOBJ_TENDON);
				option("Text", mjOBJ_TEXT);
				option("Texture", mjOBJ_TEXTURE);
				option("Tuple", mjOBJ_TUPLE);
				ImGui::EndPopup();
			}

			ImGui::EndTable();
		}
	}
	ImGui::EndChild();

	// Initialize the split height.
	const ImVec2 region = ImGui::GetContentRegionAvail();
	if (region.y > 60.0f) {
		if (ctx.editor_split < 0) {
			ctx.editor_split = region.y * 0.7f;
		}
		ctx.editor_split = std::clamp(ctx.editor_split, 20.0f, region.y - 40.0f);
	}

	mjsElement *element = spec_editor_.GetActiveElement();

	bool open = element != nullptr;
	if (ImGui_BeginHSplit("SpecEditorTree", &ctx.editor_split, &open)) {
		SpecTreeGui(&element, spec_editor_.GetActiveSpec(), &spec_editor_);
		open = element != nullptr;
		spec_editor_.SetActiveElement(element);

		if (ImGui_HSplit("SpecEditorProperties", &ctx.editor_split, &open)) {
			ImGui::Text("%s", mju_type2Str(element->elemtype));
			ImGui::SameLine();
			ImGui::Text("(%d)", mjs_getId(element));
			ImGui::Separator();

			ElementSpecGui(element, &spec_editor_);
		}
		ImGui_EndHSplit(open);
		if (!open) {
			spec_editor_.SetActiveElement(nullptr);
		}
	}
}

void App::HelpGui()
{
	// With ConfigMacOSXBehaviors, imgui swaps the Cmd and Ctrl keys, so
	// ImGuiMod_Ctrl chords and io.KeyCtrl match the Command key on macOS.
	const char *mod = ImGui::GetIO().ConfigMacOSXBehaviors ? "Cmd" : "Ctrl";

	const float pad    = ImGui::GetStyle().ItemSpacing.x;
	const float indent = pad * 2;
	const float col0   = ImGui::CalcTextSize("Toggle Fullscreen").x + pad;
	const float col1   = ImGui::CalcTextSize("Ctrl+R-Dblclick").x + pad + indent;
	const float col2   = ImGui::CalcTextSize("Center of Mass").x + pad + indent;
	const float col3   = ImGui::CalcTextSize("M").x + pad + indent;
	ImGui::Dummy(ImVec2(col0 + col1 + col2 + col3, 0));
	ImGui::Columns(4);
	ImGui::SetColumnWidth(0, col0);
	ImGui::SetColumnWidth(1, col1);
	ImGui::SetColumnWidth(2, col2);
	ImGui::SetColumnWidth(3, col3);

	ImGui::SeparatorText("Windows & UI");
	ImGui::Text("Help");
	ImGui::Text("Info");
	ImGui::Text("Profiler");
	ImGui::Text("Toggle Fullscreen");
	ImGui::Text("Toggle Left UI");
	ImGui::Text("Toggle Right UI");
	ImGui::Text("Font Bigger");
	ImGui::Text("Font Smaller");
	ImGui::SeparatorText("Simulation");
	ImGui::Text("Toggle Pause");
	ImGui::Text("Reset Sim");
	ImGui::Text("Step Back");
	ImGui::Text("Step Forward");
	ImGui::Text("Speed Up");
	ImGui::Text("Speed Down");
	ImGui::Text("Copy Keyframe");
	ImGui::SeparatorText("Camera");
	ImGui::Text("Tumble Camera");
	ImGui::Text("Prev Camera");
	ImGui::Text("Next Camera");
	ImGui::Text("Align Camera");
	ImGui::Text("Orbit Camera");
	ImGui::Text("Pan Camera");
	ImGui::Text("Zoom Camera");
	ImGui::Text("Center Camera");
	ImGui::Text("Track Camera");
	ImGui::SeparatorText("Selection");
	ImGui::Text("Select");
	ImGui::Text("Select Parent");
	ImGui::Text("Rotate Object");
	ImGui::Text("Move Object");
	ImGui::SeparatorText("Visualization");
	ImGui::Text("Cycle Frames");
	ImGui::Text("Cycle Labels");
	ImGui::Text("Geom Group");
	ImGui::Text("Site Group");

	ImGui::NextColumn();
	ImGui::Indent(indent);
	ImGui::SeparatorText("");
	ImGui::Text("F1");
	ImGui::Text("F2");
	ImGui::Text("F3");
	ImGui::Text("F11");
	ImGui::Text("Tab");
	ImGui::Text("Sh+Tab");
	ImGui::Text("%s+=", mod);
	ImGui::Text("%s+-", mod);
	ImGui::SeparatorText("");
	ImGui::Text("Spc");
	ImGui::Text("Bksp");
	ImGui::Text("Left");
	ImGui::Text("Right");
	ImGui::Text("+");
	ImGui::Text("-");
	ImGui::Text("%s+C", mod);
	ImGui::SeparatorText("");
	ImGui::Text("Esc");
	ImGui::Text("[");
	ImGui::Text("]");
	ImGui::Text("%s+A", mod);
	ImGui::Text("L-Drag");
	ImGui::Text("[Sh+]R-Drag");
	ImGui::Text("Scroll");
	ImGui::Text("R-Dblclick");
	ImGui::Text("%s+R-Dblclick", mod);
	ImGui::SeparatorText("");
	ImGui::Text("Dblclick");
	ImGui::Text("PgUp");
	ImGui::Text("%s+L-Drag", mod);
	ImGui::Text("%s+R-Drag", mod);
	ImGui::SeparatorText("");
	ImGui::Text("F6");
	ImGui::Text("F7");
	ImGui::Text("0-5");
	ImGui::Text("Sh+0-5");

	ImGui::NextColumn();
	ImGui::Indent(indent);
	ImGui::SeparatorText("Flags");
	ImGui::Text("Activation");
	ImGui::Text("Actuator");
	ImGui::Text("Auto Connect");
	ImGui::Text("Body Tree");
	ImGui::Text("Camera");
	ImGui::Text("Center of Mass");
	ImGui::Text("Constraint");
	ImGui::Text("Contact Force");
	ImGui::Text("Contact Point");
	ImGui::Text("Contact Split");
	ImGui::Text("Convex Hull");
	ImGui::Text("Inertia");
	ImGui::Text("Island");
	ImGui::Text("Joint");
	ImGui::Text("Light");
	ImGui::Text("Mesh Tree");
	ImGui::Text("Perturb Force");
	ImGui::Text("Perturb Object");
	ImGui::Text("Range Finder");
	ImGui::Text("Scale Inertia");
	ImGui::Text("Skin");
	ImGui::Text("Static Body");
	ImGui::Text("Tendon");
	ImGui::Text("Texture");
	ImGui::Text("Transparent");
	ImGui::Text("Wireframe");

	ImGui::NextColumn();
	ImGui::Indent(indent);
	ImGui::SeparatorText("");
	ImGui::Text(",");
	ImGui::Text("U");
	ImGui::Text("A");
	ImGui::Text("`");
	ImGui::Text("Q");
	ImGui::Text("M");
	ImGui::Text("E");
	ImGui::Text("F");
	ImGui::Text("C");
	ImGui::Text("P");
	ImGui::Text("H");
	ImGui::Text("I");
	ImGui::Text("N");
	ImGui::Text("J");
	ImGui::Text("Z");
	ImGui::Text("\\");
	ImGui::Text("B");
	ImGui::Text("O");
	ImGui::Text("Y");
	ImGui::Text("'");
	ImGui::Text(";");
	ImGui::Text("D");
	ImGui::Text("V");
	ImGui::Text("X");
	ImGui::Text("T");
	ImGui::Text("W");

	ImGui::Columns();
}

void App::ToolBarGui(ViewerUiContext &ctx)
{
	ImGui::PushStyleVar(ImGuiStyleVar_CellPadding, ImVec2(0, 0));
	if (ImGui::BeginTable("##ToolBarTable", 2)) {
		ScopedStyle style;
		style.Var(ImGuiStyleVar_ItemSpacing,
		          ImVec2(ImGui::GetStyle().ItemSpacing.x * 2.0f, ImGui::GetStyle().ItemSpacing.y));

		const float label_width     = GetExpectedLabelWidth();
		const float copy_btn_width  = ImGui::GetFrameHeight();
		const float sp              = ImGui::GetStyle().ItemSpacing.x;
		const float right_width     = copy_btn_width + label_width + sp + label_width + sp + label_width;
		const float separator_width = ImGui::GetFrameHeight() * .6f;

		ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthStretch);
		ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthFixed, right_width);

		ImGui::TableNextColumn();
		ImGui::Dummy(ImVec2(ImGui::GetStyle().WindowPadding.x, 0.0f));
		ImGui::SameLine(0.0f, 0.0f);

		const float btn_size = ImGui::GetFrameHeight();
		const ImVec2 square_size(btn_size, btn_size);

		// Reload button.
		{
			style.Var(ImGuiStyleVar_FrameRounding, 2.0f);
			if (ImGui::Button(ICON_RELOAD_MODEL, square_size)) {
				RequestModelReload(ctx);
			}
			ImGui::SetItemTooltip("%s", "Reload");
		}

		// Reset button.
		ImGui::SameLine(0, 0.5 * separator_width);
		if (ImGui::Button(ICON_RESET_MODEL, square_size)) {
			ViewerReset(ctx);
		}
		ImGui::SetItemTooltip("%s", "Reset");

		// Combined (Pause, Play) widget and Speed selection.
		ImGui::SameLine(0, separator_width);
		StepControlGui(&step_control_, tmp_.speed_index);

		ImGui::SameLine(0, separator_width);
		TimelineScrubberGui(model(), data(), step_control_, timeline_);
		ApplyTimelineScrub(ctx);

		ImGui::TableNextColumn();

		CameraSelectionGui(model(), data(), *ctx.camera, ctx.camera_idx);

		ImGui::SameLine();
		ImGui::BeginDisabled(!MutationAllowed(ctx.may_mutate));
		LabelSelectionGui(ctx.vis_options);

		ImGui::SameLine();
		FrameSelectionGui(ctx.vis_options);
		ImGui::EndDisabled();

		ImGui::EndTable();
	}
	ImGui::PopStyleVar();
}

void App::StatusBarGui(ViewerUiContext &ctx)
{
	if (ImGui::BeginTable("##StatusBarTable", 2)) {
		ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthStretch);
		ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthFixed);
		ImGui::TableNextColumn();

		if (!has_model()) {
			ImGui::Text("No model loaded");
		} else if (step_control_.GetPauseState() == PauseState::kNormalPaused) {
			ImGui::Text("Paused");
		} else {
			ImGui::Text("Running");
		}

		ImGui::TableNextColumn();
		Console::Get().StatusGui(&ctx.console);

		ImGui::EndTable();
	}
}

void App::MainMenuGui(ViewerUiContext &ctx)
{
	const bool native       = IsNative(ctx);
	const bool host_tooling = native || IsActiveWeb(ctx);
	ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing,
	                    ImVec2(12.0f * ImGui::GetStyle().FontScaleDpi, ImGui::GetStyle().ItemSpacing.y));
	if (ImGui::BeginMainMenuBar()) {
		if (ImGui::BeginMenu("File")) {
#ifndef __EMSCRIPTEN__
			// File dialogs, saves and screenshots run on the host, so Web viewers never see them.
			if (native) {
				// Cue only: the action methods ask the guard themselves.
				ImGui::BeginDisabled(!MutationAllowed(ctx.may_mutate));
				if (ImGui::MenuItem("Open Model File", "Ctrl+O")) {
					OpenFileDialog(ctx, FileDialog_Load);
				}
				ImGui::EndDisabled();
				ImGui::Separator();
				ImGui::BeginDisabled(!MutationAllowed(ctx.may_mutate));
				if (ImGui::MenuItem("Save XML", "Ctrl+S")) {
					OpenFileDialog(ctx, FileDialog_SaveXml);
				}
				if (ImGui::MenuItem("Save MJB", "Ctrl+Shift+S")) {
					OpenFileDialog(ctx, FileDialog_SaveMjb);
				}
				if (ImGui::MenuItem("Save Screenshot", "Ctrl+P")) {
					OpenFileDialog(ctx, FileDialog_SaveScreenshot);
				}
				ImGui::Separator();
				if (ImGui::MenuItem("Print Model", "Ctrl+M")) {
					OpenFileDialog(ctx, FileDialog_PrintModel);
				}
				if (ImGui::MenuItem("Print Data", "Ctrl+D")) {
					OpenFileDialog(ctx, FileDialog_PrintData);
				}
				ImGui::EndDisabled();
				ImGui::Separator();
			} else if (host_tooling && web_offer_download_) {
				// An Active Web viewer saves through its browser: the host serializes the model, it never opens a
				// host dialog or writes a file the host user picked.
				ImGui::BeginDisabled(!MutationAllowed(ctx.may_mutate));
				if (ImGui::MenuItem("Save XML")) {
					RequestModelDownload(ctx, ModelFormat::kXml);
				}
				if (ImGui::MenuItem("Save MJB")) {
					RequestModelDownload(ctx, ModelFormat::kMjb);
				}
				ImGui::EndDisabled();
				ImGui::Separator();
			}
#endif // !__EMSCRIPTEN__
			ImGui::BeginDisabled(!MutationAllowed(ctx.may_mutate));
			if (ImGui::MenuItem("Unload", "Ctrl+U")) {
				RequestUnload(ctx);
			}
			ImGui::EndDisabled();
#ifndef __EMSCRIPTEN__
			// Quit ends the host process: the native viewer, and a Web viewer while it is Active.
			if (host_tooling) {
				ImGui::Separator();
				ImGui::BeginDisabled(!MutationAllowed(ctx.may_mutate));
				if (ImGui::MenuItem("Quit", "Ctrl+Q")) {
					RequestQuit(ctx);
				}
				ImGui::EndDisabled();
			}
#endif // !__EMSCRIPTEN__
			ImGui::EndMenu();
		}

		if (ImGui::BeginMenu("Simulation")) {
			if (ImGui::MenuItem("Pause", "Space", step_control_.GetPauseState() == PauseState::kNormalPaused)) {
				if (step_control_.GetPauseState() != PauseState::kNormalPaused) {
					step_control_.SetPauseState(PauseState::kNormalPaused);
				} else {
					step_control_.SetPauseState(PauseState::kUnpaused);
				}
			}
			if (ImGui::MenuItem("Reset", "Backspace")) {
				ViewerReset(ctx);
			}
			if (ImGui::MenuItem("Reload", "Ctrl+L")) {
				RequestModelReload(ctx);
			}
			ImGui::BeginDisabled(!MutationAllowed(ctx.may_mutate) || !ReloadWorldAvailable());
			if (ImGui::MenuItem("Reload world")) {
				RequestReloadWorld(ctx);
			}
			ImGui::EndDisabled();
			if (model()->nkey > 0) {
				ImGui::Separator();
				if (ImGui::BeginMenu("Keyframes")) {
					// Shown clamped; the shared index is only written through SelectKeyframe.
					const int key_idx    = (tmp_.key_idx >= -1 && tmp_.key_idx < model()->nkey) ? tmp_.key_idx : -1;
					std::string key_name = GetKeyframeName(model(), key_idx);
					ImGui::SetNextItemWidth(200);
					if (ImGui::BeginCombo("##Key", key_name.c_str())) {
						if (ImGui::Selectable("\xE2\x80\x94", (key_idx == -1))) {
							SelectKeyframe(ctx, -1);
						}
						for (int k = 0; k < model()->nkey; k++) {
							std::string item_name = GetKeyframeName(model(), k);
							ImGui::PushID(k);
							if (ImGui::Selectable(item_name.c_str(), (key_idx == k))) {
								SelectKeyframe(ctx, k);
							}
							ImGui::PopID();
						}
						ImGui::EndCombo();
					}
					ImGui::BeginDisabled(key_idx < 0);
					if (ImGui::MenuItem("Save")) {
						SaveKeyframeIfAllowed(ctx.may_mutate, model(), data(), key_idx);
					}
					ImGui::EndDisabled();
					if (ImGui::MenuItem("Copy")) {
						std::string str = KeyframeToString(model(), data(), false);
						MaybeSaveToClipboard(str);
					}
					ImGui::EndMenu();
				}
			}
			ImGui::EndMenu();
		}

		if (ImGui::BeginMenu("View")) {
			// The settings file is the host's, so Web viewers never see these.
			if (native) {
				ImGui::BeginDisabled(!MutationAllowed(ctx.may_mutate));
				if (ImGui::MenuItem("Save Config")) {
					SaveConfig(ctx);
				}
				if (ImGui::MenuItem("Reset Config")) {
					ResetConfig(ctx);
				}
				ImGui::EndDisabled();
				ImGui::Separator();
			}

			if (ImGui::MenuItem("Options", "Tab", ctx.options_panel)) {
				ctx.options_panel = !ctx.options_panel;
			}
			if (ImGui::MenuItem("Inspector", "Shift+Tab", ctx.inspector_panel)) {
				ctx.inspector_panel = !ctx.inspector_panel;
			}
			if (host_tooling && ImGui::MenuItem("Editor (\xEF\x83\x83)", nullptr, ctx.editor_panel)) {
				ctx.editor_panel = !ctx.editor_panel;
				if (ctx.editor_panel) {
					ctx.inspector_panel = true;
				}
			}
			if (ImGui::MenuItem("Toolbar", nullptr, ctx.toolbar)) {
				ctx.toolbar = !ctx.toolbar;
			}
			if (ImGui::MenuItem("View Gizmo", nullptr, ctx.view_gizmo)) {
				ctx.view_gizmo = !ctx.view_gizmo;
			}
			if (ImGui::MenuItem("Status Bar", nullptr, ctx.status_bar)) {
				ctx.status_bar = !ctx.status_bar;
			}
			if (ImGui::MenuItem("Full Screen", "F11", ctx.full_screen)) {
				ctx.full_screen = !ctx.full_screen;
			}
			ImGui::Separator();

			if (ImGui::MenuItem("Info", "F2", ctx.info)) {
				ToggleWindow(ctx.info);
			}
			if (ImGui::MenuItem("Profiler", "F3", ctx.profiler)) {
				if (!ctx.profiler) {
					ctx.profiler           = true;
					ctx.profiler_show_iter = false;
				} else if (!ctx.profiler_show_iter) {
					ctx.profiler_show_iter = true;
				} else {
					ctx.profiler = false;
				}
			}
			if (ImGui::MenuItem("Console", nullptr, ctx.console)) {
				ToggleWindow(ctx.console);
			}
			ImGui::Separator();

			if (native) {
				if (ImGui::MenuItem("Picture-in-Picture", nullptr, tmp_.picture_in_picture)) {
					tmp_.picture_in_picture = !tmp_.picture_in_picture;
				}
				ImGui::Separator();
			}

			ThemeMenuGui(ctx.theme);

#ifdef __linux__
			if (native && ImGui::BeginMenu("Graphics Mode (Experimental)")) {
				std::optional<GraphicsMode> mode;
				if (ImGui::MenuItem("Filament OpenGL", nullptr,
				                    window_->GetGraphicsMode() == GraphicsMode::FilamentOpenGl)) {
					mode = GraphicsMode::FilamentOpenGl;
				}
				if (ImGui::MenuItem("Filament Vulkan", nullptr,
				                    window_->GetGraphicsMode() == GraphicsMode::FilamentVulkan)) {
					mode = GraphicsMode::FilamentVulkan;
				}
				if (ImGui::MenuItem("Filament Vulkan Software", nullptr,
				                    window_->GetGraphicsMode() == GraphicsMode::FilamentVulkanSoftware)) {
					mode = GraphicsMode::FilamentVulkanSoftware;
				}
				if (mode.has_value()) {
					pending_op_ = [=, this]() {
						const int width  = window_->GetWidth();
						const int height = window_->GetHeight();
						SwitchGraphicsMode(width, height, *mode);
						InitModelScene();
					};
				}
				ImGui::EndMenu();
			}
#endif // __linux__

			ImGui::EndMenu();
		}

		if (host_tooling && ImGui::BeginMenu("Plugins")) {
			ForEachPlugin<GuiPlugin>([](auto *plugin) {
				if (!plugin->update) {
					return;
				}
				if (ImGui::MenuItem(plugin->name, "", plugin->active)) {
					plugin->active = !plugin->active;
				}
			});
			ImGui::EndMenu();
		}
		if (ImGui::BeginMenu("Help")) {
			if (ImGui::MenuItem("Help", "F1", ctx.help)) {
				ToggleWindow(ctx.help);
			}
			ImGui::Separator();
			if (ImGui::MenuItem("Style Editor", "", ctx.style_editor)) {
				ctx.style_editor = !ctx.style_editor;
			}
			ImGui::Separator();
			if (ImGui::MenuItem("ImGui Demo")) {
				ctx.imgui_demo = !ctx.imgui_demo;
			}
			if (ImGui::MenuItem("ImPlot Demo")) {
				ctx.implot_demo = !ctx.implot_demo;
			}
			ImGui::Separator();
			std::string version = "Version " + std::string(mj_versionString());
			ImGui::MenuItem(version.c_str());
			ImGui::EndMenu();
		}
		ViewerRoleGui(ctx);
		ImGui::EndMainMenuBar();
	}
	ImGui::PopStyleVar();
}

void App::ViewerRoleGui(ViewerUiContext &ctx)
{
	if (!ctx.role) {
		return;
	}
	const ViewerRoleStatus status = ctx.role();
	if (status.active) {
		ctx.take_control_notice.message.clear();
	}

	ImGui::Separator();
	ImGui::PushStyleColor(ImGuiCol_Text,
	                      status.active ? ImVec4(0.30f, 0.85f, 0.40f, 1.0f) : ImVec4(0.95f, 0.75f, 0.20f, 1.0f));
	ImGui::Text("Role: %s", RoleLabel(status));
	ImGui::PopStyleColor();

	ImGui::BeginDisabled(!ctx.take_control || !CanTakeControl(status));
	if (ImGui::SmallButton("Take control")) {
		if (!AttemptTakeControl(ctx.role, ctx.take_control, ctx.take_control_notice)) {
			Console::Get().Log(mjLOG_WARNING, ctx.take_control_notice.message);
		}
	}
	ImGui::EndDisabled();
	if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
		ImGui::SetTooltip("%s", TakeControlHint(status));
	}

	if (!ctx.take_control_notice.message.empty()) {
		ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0f, 0.25f, 0.25f, 1.0f));
		ImGui::Text("%s", ctx.take_control_notice.message.c_str());
		ImGui::PopStyleColor();
	}
}

void App::FileDialogGui(ViewerUiContext &ctx)
{
	if (tmp_.file_dialog == FileDialog_None) {
		return;
	}

	ImVec2 center = ImGui::GetMainViewport()->GetCenter();
	ImGui::SetNextWindowPos(center, ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
	if (ImGui::BeginPopupModal("FileDialog", NULL, ImGuiWindowFlags_AlwaysAutoResize)) {
		const DialogResult res = tmp_.file_dialog == FileDialog_Load ? ::mujoco::studio::OpenFileDialog(tmp_.filename) :
		                                                               SaveFileDialog(tmp_.filename);

		if (res.status == DialogResult::kAccepted) {
			tmp_.last_path[tmp_.file_dialog] = res.path;
			switch (tmp_.file_dialog) {
				case FileDialog_Load:
					RequestModelLoad(ctx, res.path);
					break;
				case FileDialog_SaveXml:
					SaveModel(ctx, res.path, ModelFormat::kXml);
					break;
				case FileDialog_SaveMjb:
					SaveModel(ctx, res.path, ModelFormat::kMjb);
					break;
				case FileDialog_SaveScreenshot: {
					if (!MutationAllowed(ctx.may_mutate)) {
						WarnMutationDenied("screenshot");
						break;
					}
					if (!renderer_) {
						mju_warning("Save Screenshot ignored: this host has no render backend");
						break;
					}
					const int width  = window_->GetWidth();
					const int height = window_->GetHeight();
					auto buffer      = RenderToTexture(ctx.camera, width, height);
					SaveToWebp(width, height, buffer.data(), res.path);
					break;
				}
				case FileDialog_PrintModel:
					if (MutationAllowed(ctx.may_mutate)) {
						mj_printModel(model(), res.path.c_str());
					} else {
						WarnMutationDenied("print model");
					}
					break;
				case FileDialog_PrintData:
					if (MutationAllowed(ctx.may_mutate)) {
						mj_printData(model(), data(), res.path.c_str());
					} else {
						WarnMutationDenied("print data");
					}
					break;
				default:
					break;
			}
		}

		if (res.status != DialogResult::kError) {
			strncpy(tmp_.filename, res.path.c_str(), res.path.size());
			tmp_.filename[res.path.size()] = 0;
		}
		if (res.status != DialogResult::kPending) {
			tmp_.file_dialog = FileDialog_None;
			ImGui::CloseCurrentPopup();
			window_->EnableWindowResizing();
		}
		ImGui::EndPopup();
	}

	if (!ImGui::IsPopupOpen("FileDialog") && tmp_.file_dialog != FileDialog_None) {
		const std::string &src = tmp_.last_path[tmp_.file_dialog];
		strncpy(tmp_.filename, src.c_str(), src.size());
		tmp_.filename[src.size()] = 0;
		ImGui::OpenPopup("FileDialog");
		window_->DisableWindowResizing();
	}
}

App::UiState::Dict App::UiState::ToDict() const
{
	return {
		{ "theme", std::to_string(static_cast<int>(theme)) },
		{ "font_scale", std::to_string(font_scale) },
		{ "window_width", std::to_string(window_width) },
		{ "window_height", std::to_string(window_height) },
		{ "nthread", std::to_string(nthread) },
	};
}

void App::UiState::FromDict(const Dict &dict)
{
	*this         = UiState();
	theme         = ReadIniValue(dict, "theme", theme);
	window_width  = ReadIniValue(dict, "window_width", window_width);
	window_height = ReadIniValue(dict, "window_height", window_height);
	font_scale    = ReadIniValue(dict, "font_scale", font_scale);
	nthread       = ReadIniValue(dict, "nthread", nthread);
}
} // namespace mujoco::studio
