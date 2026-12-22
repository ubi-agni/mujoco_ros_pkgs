include_guard()

# Reject removed public cache variables (no compatibility aliases).
if(DEFINED CACHE{RENDER_BACKEND})
  message(FATAL_ERROR
    "RENDER_BACKEND was removed. Configure visible GUI with WITH_GUI=ON or WITH_GUI=OFF.")
endif()
if(DEFINED CACHE{OFFSCREEN_RENDER_BACKEND})
  message(FATAL_ERROR
    "OFFSCREEN_RENDER_BACKEND was removed. Configure offscreen RenderCore with "
    "OFFSCREEN=ON or OFFSCREEN=OFF.")
endif()
if(DEFINED CACHE{OFFSCREEN_BACKEND})
  message(FATAL_ERROR
    "OFFSCREEN_BACKEND was removed. Offscreen cameras use mjrf (Filament/Vulkan); "
    "configure with OFFSCREEN=ON or OFFSCREEN=OFF. CPU vs GPU is a runtime device choice, "
    "not a CMake backend.")
endif()

set(WITH_GUI "ON" CACHE STRING "Build visible Studio GUI")
set_property(CACHE WITH_GUI PROPERTY STRINGS "ON" "OFF")
set(OFFSCREEN "ON" CACHE STRING "Build offscreen mjrf RenderCore (cameras)")
set_property(CACHE OFFSCREEN PROPERTY STRINGS "ON" "OFF")

if(NOT WITH_GUI STREQUAL "ON" AND NOT WITH_GUI STREQUAL "OFF")
  message(FATAL_ERROR "Unknown WITH_GUI='${WITH_GUI}'. Choose ON or OFF.")
endif()

if(NOT OFFSCREEN STREQUAL "ON" AND NOT OFFSCREEN STREQUAL "OFF")
  message(FATAL_ERROR "Unknown OFFSCREEN='${OFFSCREEN}'. Choose ON or OFF.")
endif()

if(DEFINED _MUJOCO_RENDER_TEST_MOCK_NO_GLFW AND _MUJOCO_RENDER_TEST_MOCK_NO_GLFW)
  set(GLFW "")
elseif(DEFINED _MUJOCO_RENDER_TEST_MOCK_GLFW)
  set(GLFW "${_MUJOCO_RENDER_TEST_MOCK_GLFW}")
else()
  find_library(GLFW libglfw.so.3) # Visible GUI builds still require GLFW3 present.
endif()

set(_MUJOCO_VISIBLE_RENDER_BACKEND "NO")
if(WITH_GUI STREQUAL "ON")
  if(GLFW)
    set(_MUJOCO_VISIBLE_RENDER_BACKEND "GLFW")
    message(STATUS "GLFW3 found. Visible GUI available.")
  else()
    message(FATAL_ERROR
      "WITH_GUI=ON requires GLFW3 (libglfw.so.3). Install GLFW or configure with WITH_GUI=OFF.")
  endif()
endif()

set(_MUJOCO_RESOLVED_OFFSCREEN "NO")
if(OFFSCREEN STREQUAL "ON")
  set(_MUJOCO_RESOLVED_OFFSCREEN "MJRF")
  message(STATUS "Offscreen RenderCore enabled (mjrf / Filament Vulkan).")
else()
  message(STATUS "Offscreen RenderCore disabled.")
endif()

message(STATUS "configured visible GUI backend: ${_MUJOCO_VISIBLE_RENDER_BACKEND}")
message(STATUS "configured offscreen RenderCore backend: ${_MUJOCO_RESOLVED_OFFSCREEN}")

# The header keeps the mujoco_nexus/ include prefix of the RenderCore headers.
file(MAKE_DIRECTORY ${GENERATED_HEADERS_DIR}/mujoco_nexus)
set(_render_backend_header_value ${_MUJOCO_VISIBLE_RENDER_BACKEND})
set(_offscreen_render_backend_header_value ${_MUJOCO_RESOLVED_OFFSCREEN})
configure_file(
  ${CMAKE_CURRENT_LIST_DIR}/header_templates/render_backend.hpp.in
  ${GENERATED_HEADERS_DIR}/mujoco_nexus/render_backend.hpp
)

list(APPEND ${PROJECT_NAME}_INCLUDE_DIRS
  ${GENERATED_HEADERS_DIR}
)

# Install header file
# catkin_lint: ignore_once external_file
install(FILES ${GENERATED_HEADERS_DIR}/mujoco_nexus/render_backend.hpp
  DESTINATION ${GENERATED_HEADERS_INSTALL_DIR}
)
