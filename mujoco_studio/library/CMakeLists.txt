# Copyright 2021 DeepMind Technologies Limited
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
# Changed by us (David P. Leins): builds only the Studio shared library (libmujoco_studio.so) and
# links it against the MuJoCo release in MUJOCO_DIR instead of building libmujoco.

cmake_minimum_required(VERSION 3.16)

# Make CMAKE_C_VISIBILITY_PRESET work properly.
set(CMAKE_POLICY_DEFAULT_CMP0063 NEW)
# INTERPROCEDURAL_OPTIMIZATION is enforced when enabled.
set(CMAKE_POLICY_DEFAULT_CMP0069 NEW)
# Default to GLVND if available.
set(CMAKE_POLICY_DEFAULT_CMP0072 NEW)
# Let plain variables override option() in the fetched dependencies.
set(CMAKE_POLICY_DEFAULT_CMP0077 NEW)

project(
  mujoco_studio
  VERSION 4.0.1
  DESCRIPTION "MuJoCo Studio library"
  LANGUAGES C CXX
)

if(NOT (UNIX AND NOT APPLE))
  message(FATAL_ERROR "The Studio library build supports Linux only.")
endif()

set(MUJOCO_DIR "" CACHE PATH "MuJoCo ${PROJECT_VERSION} release prefix to link against")
set(_mujoco_lib "${MUJOCO_DIR}/lib/libmujoco.so.${PROJECT_VERSION}")
if(NOT EXISTS "${_mujoco_lib}" OR NOT EXISTS "${MUJOCO_DIR}/include/mujoco/mujoco.h")
  message(FATAL_ERROR
    "MUJOCO_DIR='${MUJOCO_DIR}' must hold the MuJoCo ${PROJECT_VERSION} release "
    "(lib/libmujoco.so.${PROJECT_VERSION} and include/mujoco/mujoco.h).")
endif()
add_library(mujoco::mujoco SHARED IMPORTED)
set_target_properties(mujoco::mujoco PROPERTIES
  IMPORTED_LOCATION "${_mujoco_lib}"
  INTERFACE_INCLUDE_DIRECTORIES "${MUJOCO_DIR}/include"
)

list(APPEND CMAKE_MODULE_PATH "${PROJECT_SOURCE_DIR}/cmake")

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE "Release" CACHE STRING "Build type" FORCE)
endif()

include(GNUInstallDirs)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/${CMAKE_INSTALL_BINDIR}")
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/${CMAKE_INSTALL_LIBDIR}")
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/${CMAKE_INSTALL_LIBDIR}")

set(OpenGL_GL_PREFERENCE GLVND)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(CMAKE_C_VISIBILITY_PRESET hidden)
set(CMAKE_CXX_VISIBILITY_PRESET hidden)
set(CMAKE_VISIBILITY_INLINES_HIDDEN ON)
add_compile_options(-fdata-sections -ffunction-sections)
if(NOT DEFINED CMAKE_INTERPROCEDURAL_OPTIMIZATION AND NOT CMAKE_BUILD_TYPE STREQUAL "Debug")
  set(CMAKE_INTERPROCEDURAL_OPTIMIZATION ON)
endif()

# Every dependency is linked statically into libmujoco_studio.so.
set(BUILD_SHARED_LIBS OFF CACHE INTERNAL "")
set(BUILD_TESTING OFF CACHE INTERNAL "")

include(FetchContent)
include(FindOrFetch)

set(MUJOCO_DEP_VERSION_abseil
    2065f4ded0558c6f89fee67c8e5228feb4eb960e # LTS 20260817.0
    CACHE STRING "Version of `abseil` to be fetched."
)
mark_as_advanced(MUJOCO_DEP_VERSION_abseil)
set(ABSL_PROPAGATE_CXX_STD ON)
set(ABSL_BUILD_TESTING OFF)
set(ABSL_PATCH_COMMAND
  git --git-dir=. -c core.autocrlf=false -c core.whitespace=cr-at-eol apply --verbose --whitespace=fix --ignore-space-change ${PROJECT_SOURCE_DIR}/cmake/abseil-cpp-source_location.patch
)
findorfetch(
  USE_SYSTEM_PACKAGE
  OFF
  PACKAGE_NAME
  absl
  LIBRARY_NAME
  abseil-cpp
  GIT_REPO
  https://github.com/abseil/abseil-cpp.git
  GIT_TAG
  ${MUJOCO_DEP_VERSION_abseil}
  TARGETS
  absl::core_headers
  EXCLUDE_FROM_ALL
  PATCH_COMMAND
  ${ABSL_PATCH_COMMAND}
)

add_subdirectory(src/render/filament)
add_subdirectory(studio)
