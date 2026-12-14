# Copyright 2025 DeepMind Technologies Limited
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     https://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
#
# Changed by us (David P. Leins): builds only the Linux Studio shared library; the mujoco_studio
# executable, the WASM targets and the macOS/Windows sources are dropped.

cmake_minimum_required(VERSION 3.16)

include(third_party_deps/atkinson_hyperlegible_mono)
include(third_party_deps/atkinson_hyperlegible_next)
include(third_party_deps/dear_imgui)
include(third_party_deps/font_awesome)
include(third_party_deps/implot)
include(third_party_deps/libwebp)
include(third_party_deps/sdl2)

set(MUJOCO_STUDIO_PLATFORM_TARGET_NAME mujoco_studio_platform)

add_library(${MUJOCO_STUDIO_PLATFORM_TARGET_NAME} STATIC)

target_sources(${MUJOCO_STUDIO_PLATFORM_TARGET_NAME}
    PRIVATE
        hal/filament_renderer.cc
        hal/filament_renderer.h
        hal/graphics_mode.cc
        hal/graphics_mode.h
        hal/vulkan_probe.cc
        hal/vulkan_probe.h
        hal/window.cc
        hal/window.h
        io/resources.cc
        io/resources.h
        render/model_scene.cc
        render/model_scene.h
        sim/model_holder.cc
        sim/model_holder.h
        sim/sim_history.cc
        sim/sim_history.h
        sim/sim_profiler.cc
        sim/sim_profiler.h
        sim/sim_control.cc
        sim/sim_control.h
        sim/step_control.cc
        sim/step_control.h
        ux/camera_control.cc
        ux/camera_control.h
        ux/console.cc
        ux/console.h
        ux/enum_utils.h
        ux/file_dialog.h
        ux/file_dialog_zenity.cc
        ux/fonts.cc
        ux/fonts.h
        ux/gui.cc
        ux/gui.h
        ux/gui_helpers.cc
        ux/gui_helpers.h
        ux/gui_spec.cc
        ux/gui_spec.h
        ux/gui_theme.h
        ux/imgui_widgets.cc
        ux/imgui_widgets.h
        ux/interaction.cc
        ux/interaction.h
        ux/mutation_guard.h
        ux/viewer_role.h
        ux/viewer_ui_context.h
        ux/object_launcher_plugin.cc
        ux/picture_gui.h
        ux/picture_gui.cc
        ux/plugin.cc
        ux/plugin.h
        ux/spec_editor.cc
        ux/spec_editor.h
        ux/theme.cc
        ux/theme.h
        ux/well_tempered.h
)

target_include_directories(${MUJOCO_STUDIO_PLATFORM_TARGET_NAME}
    PRIVATE
        ${PROJECT_SOURCE_DIR}
        ${PROJECT_SOURCE_DIR}/src
)

mujoco_add_dear_imgui_sdl2_backend()

target_link_libraries(${MUJOCO_STUDIO_PLATFORM_TARGET_NAME}
    dear_imgui
    dear_imgui_SDL2
    dear_imgui_OpenGL3
    dear_imgui_stdlib
    implot
    mujoco::filament
    mujoco::mujoco
    SDL2::SDL2-static
)

# The dependency fetchers run in function scope, so read the source dirs back from FetchContent;
# they differ from <build>/_deps when a dependency tree is pre-seeded.
foreach(_font atkinson_hyperlegible_next font_awesome atkinson_hyperlegible_mono)
    FetchContent_GetProperties(${_font})
endforeach()

set(STUDIO_ASSETS_STAGE_DIR ${CMAKE_RUNTIME_OUTPUT_DIRECTORY}/assets)
add_custom_target(mujoco_studio_assets
    COMMAND ${CMAKE_COMMAND} -E make_directory "${STUDIO_ASSETS_STAGE_DIR}"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "${atkinson_hyperlegible_next_SOURCE_DIR}/fonts/variable/AtkinsonHyperlegibleNext[wght].ttf"
            "${font_awesome_SOURCE_DIR}/fonts/fontawesome-webfont.ttf"
            "${atkinson_hyperlegible_mono_SOURCE_DIR}/fonts/ttf/AtkinsonHyperlegibleMono-Regular.ttf"
            "${STUDIO_ASSETS_STAGE_DIR}"
    COMMAND ${CMAKE_COMMAND} -E copy_directory
            "${CMAKE_BINARY_DIR}/src/render/filament/assets"
            "${STUDIO_ASSETS_STAGE_DIR}"
    COMMENT "Staging Studio fonts and Filament assets into ${STUDIO_ASSETS_STAGE_DIR}")
add_dependencies(mujoco_studio_assets mujoco_filament_assets)

# Shared library for executables that register their own plugins and then call
# LaunchStudio. Only the mujoco::studio API is exported; the bundled
# third-party dependencies (Filament, SDL2, Dear ImGui, Abseil, ...) stay
# hidden so they cannot clash with copies loaded by the host process.
add_library(mujoco_studio_library SHARED
    app.cc
    app.h
    launcher.cc
    launcher.h
    web/web_ui_port.cc
    web/web_ui_port.h
    ${PROJECT_SOURCE_DIR}/src/web/headless_ui_session.cc
    ${PROJECT_SOURCE_DIR}/src/web/headless_ui_session.h
    ${PROJECT_SOURCE_DIR}/src/web/logging.h
    ${PROJECT_SOURCE_DIR}/src/web/ui_codec.cc
    ${PROJECT_SOURCE_DIR}/src/web/ui_codec.h
)
target_include_directories(mujoco_studio_library
    PRIVATE
        ${PROJECT_SOURCE_DIR}
        ${PROJECT_SOURCE_DIR}/src
        ${PROJECT_SOURCE_DIR}/src/web
)
target_link_libraries(mujoco_studio_library
    PRIVATE
        absl::flags
        absl::flags_parse
        dear_imgui
        implot
        mujoco::mujoco
        mujoco::platform
        webp
)
# Self-registering plugin TUs (mjPLUGIN_LIB_INIT) have no referenced symbols,
# so the linker discards them when they arrive inside a static archive.
target_link_options(mujoco_studio_library PRIVATE
    "-Wl,--whole-archive,$<TARGET_FILE:mujoco_studio_platform>,--no-whole-archive")
add_dependencies(mujoco_studio_library mujoco_studio_assets)

add_library(mujoco::platform ALIAS ${MUJOCO_STUDIO_PLATFORM_TARGET_NAME})

# The version script can only export symbols with default visibility.
set_target_properties(mujoco_studio_platform mujoco_studio_library mujoco_filament PROPERTIES
    CXX_VISIBILITY_PRESET default
)
set_target_properties(mujoco_studio_library PROPERTIES
    OUTPUT_NAME mujoco_studio
    INSTALL_RPATH "$ORIGIN"
)
# Filament's BlueGL assembly lacks a .note.GNU-stack section, which would
# otherwise mark the whole library as needing an executable stack.
target_link_options(mujoco_studio_library PRIVATE
    "-Wl,--version-script=${CMAKE_CURRENT_SOURCE_DIR}/studio_library.lds"
    "-Wl,-z,noexecstack")
set_property(TARGET mujoco_studio_library APPEND PROPERTY
    LINK_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/studio_library.lds")
install(
  TARGETS mujoco_studio_library
  LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}" COMPONENT studio_library
)
# Studio resolves assets relative to the module that contains it.
install(
  DIRECTORY "${STUDIO_ASSETS_STAGE_DIR}"
  DESTINATION "${CMAKE_INSTALL_LIBDIR}" COMPONENT studio_library
)
install(
  DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/"
  DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/mujoco/studio" COMPONENT studio_library
  FILES_MATCHING PATTERN "*.h"
)
