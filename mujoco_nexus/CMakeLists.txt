cmake_minimum_required(VERSION 3.16 FATAL_ERROR)
project(mujoco_nexus VERSION 2.2.0 LANGUAGES C CXX)

# Plain CMake on purpose: neither catkin nor ament_cmake, so the Core builds without a ROS environment. catkin_tools
# and colcon both build `cmake` packages, and the ament marker installed below keeps the package discoverable by the
# ament index. An ament_cmake/catkin build would ship that tool's own config, so do not switch the build type back.
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

list(APPEND CMAKE_MODULE_PATH "${PROJECT_SOURCE_DIR}/cmake")

find_package(mujoco_studio REQUIRED)
find_package(mujoco 4.1.0 REQUIRED)
find_package(tinyxml2 REQUIRED)
find_package(ZLIB REQUIRED)
# Boost.Beast (header-only) serves the web viewer.
find_package(Boost REQUIRED)
find_package(Threads REQUIRED)

set(GENERATED_HEADERS_DIR "${CMAKE_BINARY_DIR}/include")
set(GENERATED_HEADERS_INSTALL_DIR "include/mujoco_nexus")
include(CTest)
include(ConfigureRenderBackend)
# The sole Studio stager: MJR_STAGE_STUDIO_LIBRARY defaults ON for this package only.
include(ConfigureStudio)

set(MJR_NEXUS_WARNINGS
  -Wall
  -Wextra
  -Wpedantic
  -Wnon-virtual-dtor
  -Wold-style-cast
  -Wcast-align
  -Woverloaded-virtual
  -Wformat=2
  -Wno-missing-field-initializers
  -Wno-int-in-bool-context
  -Wno-sign-compare
  -Wno-unknown-pragmas
  -Werror
)

add_library(${PROJECT_NAME} SHARED
  src/middleware/collision_override.cpp
  src/middleware/middleware_core.cpp
  src/middleware/middleware_core_state_edits.cpp
  src/middleware/model_edit_batch.cpp
  src/middleware/plugin_host.cpp
  src/middleware/sim_time_policy.cpp
  src/core_log.cpp
  src/plugin_control_api.cpp
  src/studio/control_api_service.cpp
  src/runtime_options.cpp
  src/extended_params.cpp
  src/description_text_inject.cpp
  src/description_converter.cpp
  src/share_dir.cpp
  src/description_bundle.cpp
  src/mesh_uri_prep.cpp
  src/glb_visual_prep.cpp
  src/ascii_stl_convert.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_include_directories(${PROJECT_NAME} SYSTEM PRIVATE ${PROJECT_SOURCE_DIR}/third_party/cgltf)
# Extended Params public structs hold tinyxml2 documents and elements.
target_link_libraries(${PROJECT_NAME} PUBLIC mujoco::mujoco tinyxml2::tinyxml2)
target_compile_options(${PROJECT_NAME} PRIVATE ${MJR_NEXUS_WARNINGS})
# Resolves the libmujoco.so this package stages next to it (see ConfigureStudio).
set_target_properties(${PROJECT_NAME} PROPERTIES INSTALL_RPATH "$ORIGIN")
# NexusShareDir() falls back to the source tree when the library runs from a build or devel space; it locates itself
# with dladdr, so no ROS package index is involved. package:// URIs are resolved by the ROS flavors (PackageResolver).
target_compile_definitions(${PROJECT_NAME} PRIVATE MJR_NEXUS_SHARE_DEFAULT="${CMAKE_CURRENT_SOURCE_DIR}")
target_link_libraries(${PROJECT_NAME} PRIVATE ${CMAKE_DL_LIBS})

add_subdirectory(render_core)

# The Studio host: RunStudioServer, the Studio adapter and control backend, the attach/detach gate and the web viewer
# listener. The Control API Handle* bodies need only the Core, so they live in the Core library above. Middleware flavors
# advertise those handlers; neither library links a middleware.
add_library(mujoco_nexus_studio SHARED
  src/studio/attach_detach_service.cpp
  src/studio/studio_adapter.cpp
  src/studio/studio_control_backend.cpp
  src/studio/initial_load.cpp
  src/studio/description_prepare.cpp
  src/studio/dropped_model.cpp
  src/studio/studio_server.cpp
  src/studio/startup_settings.cpp
  src/studio/viewer_registry.cpp
  src/studio/web_stack.cpp
  src/studio/web/asset_probe.cpp
  src/studio/web/drop_store.cpp
  src/studio/web/model_store.cpp
  src/studio/web/session_table.cpp
  src/studio/web/web_frame.cpp
  src/studio/web/web_viewer_listener.cpp
  third_party/mujoco_studio_web/state_payload.cc
)
target_include_directories(mujoco_nexus_studio PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
# Browser state payload codec vendored from mujoco-studio (see third_party/mujoco_studio_web/README.md).
target_include_directories(mujoco_nexus_studio PRIVATE ${PROJECT_SOURCE_DIR}/third_party/mujoco_studio_web)
target_link_libraries(mujoco_nexus_studio
  PUBLIC ${PROJECT_NAME} mujoco_ros_render_core
  PRIVATE mujoco::studio ZLIB::ZLIB Threads::Threads Boost::headers
)
target_compile_options(mujoco_nexus_studio PRIVATE ${MJR_NEXUS_WARNINGS})
# studio/web/web_ui_port.h uses C++20 std::span.
target_compile_features(mujoco_nexus_studio PRIVATE cxx_std_20)
# Resolves the libmujoco_studio.so this package stages next to it.
set_target_properties(mujoco_nexus_studio PROPERTIES INSTALL_RPATH "$ORIGIN")
# asset_probe stages the packaged web_client/index.html overlay over pip wasm.
target_compile_definitions(mujoco_nexus_studio PRIVATE
  MJR_WEB_CLIENT_INDEX_DEFAULT="${CMAKE_CURRENT_SOURCE_DIR}/web_client/index.html"
)

# ROS-free Studio embed harness for in-process suites; built and installed only with the tests.
if(BUILD_TESTING)
  add_library(mujoco_nexus_studio_test_support SHARED test_support/studio_host_harness.cpp)
  target_link_libraries(mujoco_nexus_studio_test_support PUBLIC mujoco_nexus_studio)
  target_compile_options(mujoco_nexus_studio_test_support PRIVATE ${MJR_NEXUS_WARNINGS})
  set_target_properties(mujoco_nexus_studio_test_support PROPERTIES INSTALL_RPATH "$ORIGIN")
  set(MJR_NEXUS_TEST_SUPPORT_TARGETS mujoco_nexus_studio_test_support)
endif()

install(TARGETS ${PROJECT_NAME} mujoco_nexus_studio ${MJR_NEXUS_TEST_SUPPORT_TARGETS}
  EXPORT export_${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)
# The Python binding layer is shipped as source: each flavor compiles it into its own extension module against its own
# pybind11 (ROS 1 bundles a different major version than the system one), so a module never shares types with another.
install(DIRECTORY python/include/ DESTINATION include)
install(DIRECTORY python/src/ DESTINATION share/${PROJECT_NAME}/python/src FILES_MATCHING PATTERN "*.cpp")
install(DIRECTORY assets DESTINATION share/${PROJECT_NAME})
install(FILES web_client/index.html DESTINATION share/${PROJECT_NAME}/web_client)

option(BUILD_PYTHON_BINDINGS "Build the ROS-free _mujoco_nexus Python extension" OFF)
add_subdirectory(python)

if(BUILD_TESTING)
  add_subdirectory(test)
endif()

# Config package: the imported targets consumers link (mujoco_nexus::mujoco_nexus, ::mujoco_nexus_studio,
# ::mujoco_ros_render_core), plus the legacy catkin variables so `find_package(catkin COMPONENTS mujoco_nexus)` works.
configure_file(
  cmake/mujoco_nexusConfig.cmake.in
  ${CMAKE_CURRENT_BINARY_DIR}/mujoco_nexusConfig.cmake
  @ONLY
)
install(EXPORT export_${PROJECT_NAME}
  FILE export_${PROJECT_NAME}.cmake
  NAMESPACE ${PROJECT_NAME}::
  DESTINATION share/${PROJECT_NAME}/cmake
)
install(FILES
  ${CMAKE_CURRENT_BINARY_DIR}/mujoco_nexusConfig.cmake
  DESTINATION share/${PROJECT_NAME}/cmake
)
install(FILES package.xml DESTINATION share/${PROJECT_NAME})
# Ament index marker, so `ros2 pkg prefix` and ament_index lookups find the package.
file(WRITE ${CMAKE_CURRENT_BINARY_DIR}/ament_marker "")
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/ament_marker
  DESTINATION share/ament_index/resource_index/packages RENAME ${PROJECT_NAME})
