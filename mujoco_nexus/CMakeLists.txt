cmake_minimum_required(VERSION 3.16 FATAL_ERROR)
project(mujoco_nexus VERSION 2.2.0 LANGUAGES C CXX)

if(DEFINED ENV{ROS_VERSION})
  set(ROS_VERSION $ENV{ROS_VERSION})
else()
  message(FATAL_ERROR "ROS_VERSION is not defined")
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

list(APPEND CMAKE_MODULE_PATH "${PROJECT_SOURCE_DIR}/cmake")

if(ROS_VERSION EQUAL 1)
  find_package(catkin REQUIRED COMPONENTS roslib mujoco_studio)
else()
  find_package(ament_cmake REQUIRED)
  find_package(ament_index_cpp REQUIRED)
  find_package(mujoco_studio REQUIRED)
endif()
find_package(mujoco 4.1.0 REQUIRED)
find_package(tinyxml2 REQUIRED)
find_package(ZLIB REQUIRED)
# Boost.Beast (header-only) serves the web viewer.
find_package(Boost REQUIRED)
find_package(Threads REQUIRED)

if(ROS_VERSION EQUAL 1)
  if(NOT DEFINED CATKIN_DEVEL_PREFIX)
    set(CATKIN_DEVEL_PREFIX ${CMAKE_CURRENT_BINARY_DIR})
  endif()
  set(GENERATED_HEADERS_DIR "${CATKIN_DEVEL_PREFIX}/include")
  set(GENERATED_HEADERS_INSTALL_DIR "${CATKIN_GLOBAL_INCLUDE_DESTINATION}/mujoco_nexus")
else()
  set(GENERATED_HEADERS_DIR "${CMAKE_BINARY_DIR}/include")
  set(GENERATED_HEADERS_INSTALL_DIR "include/mujoco_nexus")
endif()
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

if(ROS_VERSION EQUAL 1)
  # roslib stays private: consumers never see it, so plain CMake consumers can load this config.
  catkin_package(
    INCLUDE_DIRS include
    LIBRARIES ${PROJECT_NAME} mujoco_ros_render_core mujoco_nexus_studio
    DEPENDS mujoco
    CFG_EXTRAS mujoco_nexus-extras
  )
endif()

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
# Selects the package index that resolves package:// URIs.
target_compile_definitions(${PROJECT_NAME} PRIVATE ROS_1=1 ROS_2=2 MJR_ROS_VERSION=${ROS_VERSION})
if(ROS_VERSION EQUAL 1)
  target_include_directories(${PROJECT_NAME} SYSTEM PRIVATE ${catkin_INCLUDE_DIRS})
  target_link_libraries(${PROJECT_NAME} PRIVATE ${catkin_LIBRARIES})
else()
  target_link_libraries(${PROJECT_NAME} PRIVATE ament_index_cpp::ament_index_cpp)
endif()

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
  ROS_1=1 ROS_2=2 MJR_ROS_VERSION=${ROS_VERSION}
  MJR_WEB_CLIENT_INDEX_DEFAULT="${CMAKE_CURRENT_SOURCE_DIR}/web_client/index.html"
)
if(ROS_VERSION EQUAL 1)
  target_include_directories(mujoco_nexus_studio SYSTEM PRIVATE ${catkin_INCLUDE_DIRS})
  target_link_libraries(mujoco_nexus_studio PRIVATE ${catkin_LIBRARIES})
else()
  target_link_libraries(mujoco_nexus_studio PRIVATE ament_index_cpp::ament_index_cpp)
endif()

# ROS-free Studio embed harness for in-process suites; built and installed only with the tests.
if((ROS_VERSION EQUAL 1 AND CATKIN_ENABLE_TESTING) OR (ROS_VERSION EQUAL 2 AND BUILD_TESTING))
  add_library(mujoco_nexus_studio_test_support SHARED test_support/studio_host_harness.cpp)
  target_link_libraries(mujoco_nexus_studio_test_support PUBLIC mujoco_nexus_studio)
  target_compile_options(mujoco_nexus_studio_test_support PRIVATE ${MJR_NEXUS_WARNINGS})
  set_target_properties(mujoco_nexus_studio_test_support PROPERTIES INSTALL_RPATH "$ORIGIN")
  set(MJR_NEXUS_TEST_SUPPORT_TARGETS mujoco_nexus_studio_test_support)
endif()

if(ROS_VERSION EQUAL 1)
  install(TARGETS ${PROJECT_NAME} mujoco_nexus_studio ${MJR_NEXUS_TEST_SUPPORT_TARGETS}
    LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
    ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  )
  install(DIRECTORY include/ DESTINATION ${CATKIN_GLOBAL_INCLUDE_DESTINATION})
  install(DIRECTORY assets DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
  install(FILES web_client/index.html DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/web_client)

  if(CATKIN_ENABLE_TESTING)
    add_subdirectory(test)
  endif()
else()
  install(TARGETS ${PROJECT_NAME} mujoco_nexus_studio ${MJR_NEXUS_TEST_SUPPORT_TARGETS}
    EXPORT export_${PROJECT_NAME}
    LIBRARY DESTINATION lib
    ARCHIVE DESTINATION lib
    RUNTIME DESTINATION bin
  )
  install(DIRECTORY include/ DESTINATION include)
  install(DIRECTORY assets DESTINATION share/${PROJECT_NAME})
  install(FILES web_client/index.html DESTINATION share/${PROJECT_NAME}/web_client)

  if(BUILD_TESTING)
    add_subdirectory(test)
  endif()

  configure_file(
    cmake/mujoco_nexus-extras.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/mujoco_nexus-extras.cmake
    @ONLY
  )
  ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
  ament_package(CONFIG_EXTRAS ${CMAKE_CURRENT_BINARY_DIR}/mujoco_nexus-extras.cmake)
endif()
