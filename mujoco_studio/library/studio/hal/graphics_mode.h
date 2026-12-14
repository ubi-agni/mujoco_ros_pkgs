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

#ifndef MUJOCO_STUDIO_HAL_GRAPHICS_MODE_H_
#define MUJOCO_STUDIO_HAL_GRAPHICS_MODE_H_

#include <string_view>

namespace mujoco::studio {

// Describes the configuration of the graphics and rendering systems.
enum class GraphicsMode
{
	// The Filament-based renderer running on OpenGL.
	FilamentOpenGl,

	// The Filament-based renderer running on Vulkan.
	FilamentVulkan,

	// The Filament-based renderer running on Vulkan without a window, so no display server is needed. Filament's device
	// ranking takes a GPU ICD when one enumerates a device and lavapipe (CPU) otherwise. Every headless mode resolves
	// here.
	FilamentVulkanSoftware,

	// The Filament-based renderer running on WebGL.
	FilamentWebGl,
};

bool IsFilament(GraphicsMode gfx_mode);
bool IsOpenGl(GraphicsMode gfx_mode);
bool IsVulkan(GraphicsMode gfx_mode);
bool IsWebGl(GraphicsMode gfx_mode);
bool IsHeadless(GraphicsMode gfx_mode);
bool IsSoftware(GraphicsMode gfx_mode);
// True when the live UI may offer `gfx_mode` in its Graphics Mode menu. A headless mode hides the window, so the menu
// that picked it would vanish with no way back; WebGl is the browser's, not the native window's.
bool GraphicsModeOfferedInVisibleMenu(GraphicsMode gfx_mode);

GraphicsMode GraphicsModeFromString(std::string_view str, GraphicsMode default_mode);
std::string_view GraphicsModeToString(GraphicsMode gfx_mode);

} // namespace mujoco::studio

#endif // MUJOCO_STUDIO_HAL_GRAPHICS_MODE_H_
