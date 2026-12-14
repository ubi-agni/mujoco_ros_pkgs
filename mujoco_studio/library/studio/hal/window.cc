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
// Changed by us (David P. Leins): explicit control of SDL window visibility; the close button reports a request to
// the App instead of quitting.

#include "studio/hal/window.h"

#include <algorithm>
#include <cstddef>
#include <span>
#include <string>
#include <string_view>
#include <utility>

#include <SDL.h>
#include <SDL_error.h>
#include <SDL_events.h>
#include <SDL_hints.h>
#include <SDL_render.h>
#include <SDL_stdinc.h>
#include <SDL_surface.h>
#include <SDL_syswm.h>
#include <SDL_version.h>
#include <SDL_video.h>
#include <backends/imgui_impl_sdl2.h>
#include <imgui.h>
#include <mujoco/mujoco.h>
#include "studio/hal/graphics_mode.h"
#include "studio/ux/fonts.h"

// Because X11/Xlib.h defines Status.
#ifdef Status
#undef Status
#endif

#if defined(__APPLE__)
extern void *GetNativeWindowOsx(void *window);
#endif

#if defined(__EMSCRIPTEN__)
#include <emscripten/em_js.h>

// clang-format off
EM_JS(bool, PlatformIsApple, (), {
  if (typeof navigator === "undefined") {
    return false;
  }
  const platform = (navigator.userAgentData && navigator.userAgentData.platform) ||
                   navigator.platform ||
                   "";
  if (/Mac|iPhone|iPod|iPad/i.test(platform)) {
    return true;
  }
  return /Macintosh|Mac OS X/i.test(navigator.userAgent || "");
});
// clang-format on
#endif

namespace mujoco::studio {

static ImGuiContext *InitImGui(SDL_Window *window, float content_scale, bool load_fonts)
{
	ImGuiContext *context = ImGui::CreateContext();

	ImGuiIO &io = ImGui::GetIO();
	io.BackendFlags |= ImGuiBackendFlags_RendererHasTextures;
	io.ConfigFlags |= ImGuiConfigFlags_DockingEnable;
	io.IniFilename             = nullptr;
	io.ConfigDpiScaleFonts     = true;
	io.ConfigDpiScaleViewports = true;
	// Match SDL2's double-click thresholds so trackpad double-taps register;
	// MouseSingleClickDelay (0.50s default) must exceed MouseDoubleClickTime.
	io.MouseDoubleClickTime    = 0.50f;
	io.MouseDoubleClickMaxDist = 32.0f * content_scale;
	io.MouseSingleClickDelay   = 0.60f;
#if defined(__EMSCRIPTEN__)
	if (PlatformIsApple()) {
		io.ConfigMacOSXBehaviors = true;
	}
#endif
	ImGui::StyleColorsDark();
	ImGui_ImplSDL2_InitForOther(window);

	ImGuiStyle &style = ImGui::GetStyle();
	style.ScaleAllSizes(content_scale);
	style.FontScaleDpi = content_scale;

	if (load_fonts) {
		AddStudioFonts(LoadFontResource);
	}
	return context;
}

Window::Window(std::string_view title, int width, int height, Config config)
    : width_(width), height_(height), config_(config)
{
	const bool offscreen = IsHeadless(config_.gfx_mode);
	if (offscreen) {
		// Without it SDL attaches to a real X/Wayland session when one exists, and fails without one. The SDL_VIDEODRIVER
		// environment variable still overrides the hint.
		SDL_SetHint(SDL_HINT_VIDEODRIVER, "dummy");
		SDL_SetHint(SDL_HINT_RENDER_DRIVER, "software");
		SDL_SetHint(SDL_HINT_FRAMEBUFFER_ACCELERATION, "0");
	} else {
		SDL_SetHint(SDL_HINT_FRAMEBUFFER_ACCELERATION, "1");
		SDL_GL_SetAttribute(SDL_GL_MULTISAMPLEBUFFERS, 1);
		SDL_GL_SetAttribute(SDL_GL_MULTISAMPLESAMPLES, 16);
	}

	// Closing the last window must not synthesize SDL_QUIT: the App decides whether the close button quits. Set before
	// every SDL_Init, because SDL_Quit clears all hints (graphics mode switches re-create the window).
	SDL_SetHint(SDL_HINT_QUIT_ON_LAST_WINDOW_CLOSE, "0");
	if (SDL_Init(SDL_INIT_VIDEO | SDL_INIT_EVENTS) != 0) {
		mju_error("Error initializing SDL: %s", SDL_GetError());
	}

	int window_flags = SDL_WINDOW_RESIZABLE | SDL_WINDOW_ALLOW_HIGHDPI;
	// Headless never shows a UI. hide_window also hides a non-headless window. Neither forces show.
	if (config_.hide_window || offscreen) {
		window_flags |= SDL_WINDOW_HIDDEN;
	}
	if (IsVulkan(config_.gfx_mode)) {
		// The dummy video driver rejects SDL_WINDOW_VULKAN, and headless Filament has no swap chain on this window.
		if (!offscreen) {
			window_flags |= SDL_WINDOW_VULKAN;
		}
	} else if (IsWebGl(config_.gfx_mode)) {
		window_flags |= SDL_WINDOW_OPENGL;
		SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 3);
		SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 0);
		SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_ES);
	} else if (IsOpenGl(config_.gfx_mode) && !offscreen) {
		// On Windows, SDL_WINDOW_OPENGL makes SDL call SetPixelFormat on the HWND,
		// which can only be set once and would block Filament's PlatformWGL.
#if !defined(__WIN32__)
		window_flags |= SDL_WINDOW_OPENGL;
		SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 3);
		SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 0);
#endif
	} else if (!offscreen) {
		mju_error("Unsupported window config: %d", config_.gfx_mode);
	}

	const float content_scale = std::max(1.0f, ImGui_ImplSDL2_GetContentScaleForDisplay(0));
	width_                    = width * content_scale;
	height_                   = height * content_scale;
	sdl_window_ =
	    SDL_CreateWindow(title.data(), SDL_WINDOWPOS_UNDEFINED, SDL_WINDOWPOS_UNDEFINED, width_, height_, window_flags);
	if (!sdl_window_) {
		mju_error("Error creating window: %s", SDL_GetError());
	}
	imgui_context_ = InitImGui(sdl_window_, content_scale, config.load_fonts);

	// Filament (except WebGL) manages its own swap chain including when to swap.
	// In all other cases, we'll use SDL to manage the swap chain.
	if (config_.gfx_mode == GraphicsMode::FilamentWebGl) {
		SDL_GLContext gl_context = SDL_GL_CreateContext(sdl_window_);
		SDL_GL_MakeCurrent(sdl_window_, gl_context);
	}

	// Headless keeps an SDL window only for ImGui/events; no native handle, no surface blit.
	if (offscreen) {
		sdl_renderer_ = nullptr;
	} else {
		SDL_SysWMinfo wmi;
		SDL_VERSION(&wmi.version);
		SDL_GetWindowWMInfo(sdl_window_, &wmi);

#if defined(__linux__)
		native_window_ = reinterpret_cast<void *>(wmi.info.x11.window);
#elif defined(__WIN32__)
		native_window_ = reinterpret_cast<void *>(wmi.info.win.window);
#elif defined(__APPLE__)
		native_window_ = GetNativeWindowOsx(reinterpret_cast<void *>(wmi.info.cocoa.window));
#endif
	}

	UpdateDrawableSize();
	// CreateWindow(HIDDEN), ImGui init, and Resize can still map the window on some X11/SDL builds.
	if (config_.hide_window || offscreen) {
		SDL_HideWindow(sdl_window_);
	}
}

void Window::UpdateDrawableSize()
{
	drawable_width_  = width_;
	drawable_height_ = height_;
	SDL_GL_GetDrawableSize(sdl_window_, &drawable_width_, &drawable_height_);
	scale_ = (float)drawable_width_ / (float)width_;
}

Window::~Window()
{
	ImGui_ImplSDL2_Shutdown();
	if (ImGui::GetCurrentContext() != nullptr) {
		ImGui::DestroyContext(nullptr);
	}
	SDL_DestroyWindow(sdl_window_);
	SDL_Quit();
}

void Window::SetTitle(std::string_view title)
{
	SDL_SetWindowTitle(sdl_window_, title.data());
}

void Window::Resize(int width, int height)
{
	SDL_SetWindowSize(sdl_window_, width, height);
	SDL_SetWindowPosition(sdl_window_, SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED);

	SDL_GetWindowSize(sdl_window_, &width_, &height_);
	UpdateDrawableSize();
	if (config_.hide_window || IsHeadless(config_.gfx_mode)) {
		SDL_HideWindow(sdl_window_);
	}
}

void Window::DisableWindowResizing()
{
	SDL_SetWindowResizable(sdl_window_, SDL_FALSE);
}
void Window::EnableWindowResizing()
{
	SDL_SetWindowResizable(sdl_window_, SDL_TRUE);
}

bool Window::TakeCloseRequest()
{
	return std::exchange(close_requested_, false);
}

std::string Window::GetDropFile()
{
	std::string tmp;
	std::swap(tmp, drop_file_);
	return tmp;
}

Window::Status Window::NewFrame()
{
	SDL_Event event;
	while (SDL_PollEvent(&event)) {
		ImGui_ImplSDL2_ProcessEvent(&event);

		if (event.type == SDL_QUIT) {
			should_exit_ = true;
		} else if (event.type == SDL_APP_WILLENTERBACKGROUND) {
			should_exit_ = true;
		} else if (event.type == SDL_WINDOWEVENT) {
			if (event.window.event == SDL_WINDOWEVENT_RESIZED) {
				SDL_GetWindowSize(sdl_window_, &width_, &height_);
				UpdateDrawableSize();
			} else if (event.window.event == SDL_WINDOWEVENT_CLOSE) {
				close_requested_ = true;
			}
		} else if (event.type == SDL_DROPFILE) {
			drop_file_ = event.drop.file;
		}
	}

	ImGui_ImplSDL2_NewFrame();
	ImGui::NewFrame();

	return should_exit_ ? kQuitting : kRunning;
}

void Window::EndFrame()
{
	// We use ImGui for input management in addition to GUI rendering so its
	// important to call ImGui::EndFrame even if we don't call ImGui::Render.
	// Note ImGui::Render internally calls ImGui::EndFrame, but so long as
	// ImGui::NewFrame has been called, ImGui::EndFrame may be called multiple
	// times; it will be a no-op.
	ImGui::EndFrame();
}

void Window::Present(std::span<const std::byte> pixels)
{
	// Headless never presents to an SDL window (Filament already rendered offscreen).
	// hide_window also skips present so surface/swap APIs cannot map a hidden window.
	(void)pixels;
	if (IsHeadless(config_.gfx_mode) || config_.hide_window) {
		return;
	}
	if (config_.gfx_mode != GraphicsMode::FilamentVulkan && config_.gfx_mode != GraphicsMode::FilamentOpenGl) {
		SDL_GL_SwapWindow(sdl_window_);
	}
}

GraphicsMode Window::GetGraphicsMode() const
{
	return config_.gfx_mode;
}

bool Window::IsSdlHidden() const
{
	return sdl_window_ != nullptr && (SDL_GetWindowFlags(sdl_window_) & SDL_WINDOW_HIDDEN) != 0;
}

} // namespace mujoco::studio
