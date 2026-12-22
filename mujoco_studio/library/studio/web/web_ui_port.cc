// Changed by us (David P. Leins): byte-level port that draws Studio's UI in a headless Dear ImGui context for one
// web viewer and encodes it in the Studio UI wire format.

#include "studio/web/web_ui_port.h"

#include <algorithm>
#include <chrono>
#include <map>
#include <mutex>
#include <stdexcept>
#include <string_view>
#include <utility>

#include <imgui.h>
#include <imgui_internal.h>
#include <implot.h>

#include "headless_ui_session.h"
#include "studio/io/resources.h"
#include "studio/ux/fonts.h"

namespace mujoco::studio {

namespace {

// Restores the Dear ImGui and ImPlot contexts that were current when it was created, including none. Studio creates
// its own contexts without making them current explicitly, so every switch to the headless contexts goes through
// this.
class SavedContexts
{
public:
	SavedContexts() : imgui_(ImGui::GetCurrentContext()), implot_(ImPlot::GetCurrentContext()) {}
	~SavedContexts()
	{
		ImGui::SetCurrentContext(imgui_);
		ImPlot::SetCurrentContext(implot_);
	}

	SavedContexts(const SavedContexts &)            = delete;
	SavedContexts &operator=(const SavedContexts &) = delete;

private:
	ImGuiContext *imgui_;
	ImPlotContext *implot_;
};

// Loads every Studio font up front: AddStudioFonts skips a missing font silently, which would leave the browser
// with Dear ImGui's default font and no icons.
std::map<std::string_view, std::vector<std::byte>> LoadStudioFonts()
{
	RegisterProviders();
	std::map<std::string_view, std::vector<std::byte>> fonts;
	for (std::string_view name : { kMainFontFile, kIconFontFile, kMonoFontFile }) {
		std::vector<std::byte> data = LoadFontResource(name);
		if (data.empty()) {
			throw std::runtime_error("WebUiPort: Studio font " + std::string(name) + " could not be loaded");
		}
		fonts.emplace(name, std::move(data));
	}
	return fonts;
}

} // namespace

struct WebUiPort::Impl
{
	void MakeCurrent() const
	{
		ImGui::SetCurrentContext(imgui);
		ImPlot::SetCurrentContext(implot);
	}

	HeadlessUiSession session;
	ImGuiContext *imgui   = nullptr;
	ImPlotContext *implot = nullptr;

	// Guards generation and orders StartSession(), EndSession() and TakeMessages(), so a taken batch and its
	// generation come from the same session.
	std::mutex mutex;
	std::uint64_t generation = 0;

	// LaunchStudio thread only.
	std::chrono::steady_clock::time_point last_frame_time = std::chrono::steady_clock::now();
};

WebUiPort::WebUiPort() : impl_(std::make_unique<Impl>())
{
	const auto fonts = LoadStudioFonts();

	const SavedContexts saved;
	IMGUI_CHECKVERSION();
	impl_->imgui = ImGui::CreateContext();
	ImGui::SetCurrentContext(impl_->imgui);
	impl_->implot = ImPlot::CreateContext();
	ImPlot::SetCurrentContext(impl_->implot);

	ImGuiIO &io = ImGui::GetIO();
	io.ConfigFlags |= ImGuiConfigFlags_DockingEnable;
	// The session plays the renderer backend's part for textures: it sends them to the browser, which renders them.
	io.BackendFlags |= ImGuiBackendFlags_RendererHasTextures;
	io.BackendPlatformName     = "mujoco_studio_headless";
	io.BackendRendererName     = "mujoco_studio_web";
	io.IniFilename             = nullptr;
	io.ConfigDpiScaleFonts     = true;
	io.ConfigDpiScaleViewports = true;
	io.DisplaySize             = ImVec2(1400, 720);

	// No platform backend sets the main viewport's DPI scale; at 0 BeginMainMenuBar() asserts.
	ImGui::GetMainViewport()->DpiScale = 1.0f;

	// ImGui::SetClipboardText (Studio's Copy buttons and open-URL commands) goes to the browser.
	ImGuiPlatformIO &platform_io            = ImGui::GetPlatformIO();
	platform_io.Platform_ClipboardUserData  = &impl_->session;
	platform_io.Platform_SetClipboardTextFn = [](ImGuiContext *ctx, const char *text) {
		if (ctx == nullptr || text == nullptr) {
			return;
		}
		static_cast<HeadlessUiSession *>(ctx->PlatformIO.Platform_ClipboardUserData)->QueueClipboard(text);
	};

	ImGui::StyleColorsLight();
	AddStudioFonts([&fonts](std::string_view name) { return fonts.at(name); });
}

WebUiPort::~WebUiPort()
{
	const SavedContexts saved;
	impl_->MakeCurrent();
	ImPlot::DestroyContext(impl_->implot);
	ImGui::DestroyContext(impl_->imgui);
}

bool WebUiPort::StartSession(BytesView hello, Bytes *reply, std::uint64_t *session_generation, std::string *error)
{
	if (reply == nullptr || session_generation == nullptr || error == nullptr) {
		throw std::invalid_argument("WebUiPort::StartSession: null output pointer");
	}
	const std::lock_guard<std::mutex> lock(impl_->mutex);
	if (!impl_->session.StartSession(hello, reply, error)) {
		return false;
	}
	*session_generation = ++impl_->generation;
	return true;
}

void WebUiPort::EndSession()
{
	const std::lock_guard<std::mutex> lock(impl_->mutex);
	impl_->session.EndSession();
}

std::uint64_t WebUiPort::SessionGeneration() const
{
	const std::lock_guard<std::mutex> lock(impl_->mutex);
	return impl_->generation;
}

bool WebUiPort::PushInput(BytesView message)
{
	return impl_->session.PushInput(message);
}

UiFrameBatch WebUiPort::TakeMessages()
{
	const std::lock_guard<std::mutex> lock(impl_->mutex);
	UiFrameBatch batch;
	batch.messages           = impl_->session.TakeMessages();
	batch.frame_index        = impl_->session.LastFrameIndex();
	batch.session_generation = impl_->generation;
	return batch;
}

void WebUiPort::DriveFrame(const std::function<void()> &build_ui)
{
	if (!impl_->session.HasInput()) {
		return;
	}
	const SavedContexts saved;
	impl_->MakeCurrent();

	// Clamped: a session can start after a long idle time, and Dear ImGui expects a positive time step.
	const auto now           = std::chrono::steady_clock::now();
	const float delta_time   = std::chrono::duration<float>(now - impl_->last_frame_time).count();
	ImGui::GetIO().DeltaTime = std::clamp(delta_time, 1e-3f, 0.1f);
	impl_->last_frame_time   = now;

	impl_->session.ApplyInput();
	ImGui::NewFrame();
	try {
		build_ui();
	} catch (...) {
		// The next NewFrame() requires a finished frame. EndFrame() also unwinds windows build_ui left open; the
		// frame is not captured.
		ImGui::EndFrame();
		throw;
	}
	const ImGuiMouseCursor cursor = ImGui::GetMouseCursor();
	ImGui::Render();
	impl_->session.CaptureFrame(cursor);
}

} // namespace mujoco::studio
