
if(ROS_VERSION EQUAL 1)
  find_package(rostest REQUIRED)
  find_package(mujoco_ros_testing_utils REQUIRED)
  find_library(MJR_ROS1_ROSLIB_LIBRARY
    NAMES roslib
    PATHS ${catkin_LIBRARY_DIRS}
  )
  find_library(MJR_ROS1_ROSCONSOLE_LIBRARY
    NAMES rosconsole
    PATHS ${catkin_LIBRARY_DIRS}
  )
  if(NOT MJR_ROS1_ROSLIB_LIBRARY OR NOT MJR_ROS1_ROSCONSOLE_LIBRARY)
    message(FATAL_ERROR "ROS1 tests require the roslib and rosconsole libraries")
  endif()
elseif(ROS_VERSION EQUAL 2)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  find_package(mujoco_ros_testing_utils REQUIRED)
endif()

# Fakes of the Middleware Core interfaces live with the Core tests in mujoco_nexus.
set(MJR_NEXUS_TEST_MIDDLEWARE_DIR "${PROJECT_SOURCE_DIR}/../mujoco_nexus/test/middleware")
# The GPU-free offscreen probe backend lives with the OffscreenHost tests in mujoco_nexus.
set(MJR_NEXUS_TEST_RENDER_DIR "${PROJECT_SOURCE_DIR}/../mujoco_nexus/test/render")
# The browser state payload codec is a private header of mujoco_nexus_studio.
set(MJR_NEXUS_STUDIO_WEB_DIR "${PROJECT_SOURCE_DIR}/../mujoco_nexus/third_party/mujoco_studio_web")

# Plain (no ROS node, no launch file) gtest unit tests that compile the needed
# sources directly and never spin up a live node.
function(add_mujoco_ros_unit_test TEST_NAME)
  set(multiValueArgs SOURCES)
  cmake_parse_arguments(UT "" "" "${multiValueArgs}" ${ARGN})

  if(ROS_VERSION EQUAL 1)
    catkin_add_gtest(${TEST_NAME} ${UT_SOURCES})
  elseif(ROS_VERSION EQUAL 2)
    ament_add_gtest(${TEST_NAME} ${UT_SOURCES})
  endif()

  if(TARGET ${TEST_NAME})
    target_include_directories(${TEST_NAME} BEFORE PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/../../mujoco_ros_testing_utils/include
    )
    target_compile_definitions(${TEST_NAME} PRIVATE
      TEST_RESOURCES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/resources"
    )
    target_include_directories(${TEST_NAME} PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}
      ${CMAKE_CURRENT_SOURCE_DIR}/plugin_host
      ${CMAKE_CURRENT_SOURCE_DIR}/render
      ${MJR_NEXUS_TEST_MIDDLEWARE_DIR}
      ${MJR_NEXUS_TEST_RENDER_DIR}
      ${PROJECT_SOURCE_DIR}/include
      ${GENERATED_HEADERS_DIR}
      ${mujoco_include_DIRS}
    )
    set(MJR_UNIT_LINK_MAIN TRUE)
    if(TEST_NAME STREQUAL "viewer_geom_defaults_test")
      set(MJR_UNIT_LINK_MAIN FALSE)
    elseif(TEST_NAME STREQUAL "viewer_registry_test" OR TEST_NAME STREQUAL "web_model_store_test"
        OR TEST_NAME STREQUAL "web_session_test" OR TEST_NAME STREQUAL "web_asset_probe_test")
      set(MJR_UNIT_LINK_MAIN FALSE)
      target_link_libraries(${TEST_NAME} mujoco_nexus::mujoco_nexus_studio mujoco::studio)
      if(TEST_NAME STREQUAL "web_model_store_test")
        target_link_libraries(${TEST_NAME} ZLIB::ZLIB)
      endif()
    elseif(TEST_NAME STREQUAL "web_payload_test")
      set(MJR_UNIT_LINK_MAIN FALSE)
      target_include_directories(${TEST_NAME} PRIVATE ${MJR_NEXUS_STUDIO_WEB_DIR})
      target_link_libraries(${TEST_NAME} mujoco_nexus::mujoco_nexus_studio mujoco::studio ZLIB::ZLIB)
    elseif(TEST_NAME STREQUAL "server_context_test")
      set(MJR_UNIT_LINK_MAIN FALSE)
      target_sources(${TEST_NAME} PRIVATE
        ../src/sensor_hub.cpp
        ../src/server_context.cpp
        ../src/offscreen_camera_publisher.cpp
      )
      target_link_libraries(${TEST_NAME} mujoco_nexus::mujoco_ros_render_core)
    elseif(TEST_NAME STREQUAL "sensor_hub_test")
      set(MJR_UNIT_LINK_MAIN FALSE)
      target_sources(${TEST_NAME} PRIVATE ../src/sensor_hub.cpp)
    elseif(TEST_NAME STREQUAL "offscreen_transport_test")
      # Keep transport validation master-free. The production transport methods
      # remain in mujoco_ros for runtime/integration coverage; this unit uses
      # the header-only validation seam and queue/status primitives.
      set(MJR_UNIT_LINK_MAIN FALSE)
    elseif(TEST_NAME STREQUAL "render_core_consumer_test")
      set(MJR_UNIT_LINK_MAIN FALSE)
      target_link_libraries(${TEST_NAME} mujoco_nexus::mujoco_ros_render_core)
    else()
      target_link_libraries(${TEST_NAME} mujoco_ros)
    endif()
    target_link_libraries(${TEST_NAME}
      mujoco::mujoco
      mujoco_nexus::mujoco_nexus
      project_option
      project_warning
    )
    if(NOT MJR_UNIT_LINK_MAIN)
      if(ROS_VERSION EQUAL 1)
        # Master-free units compile package .cpp directly. Sources that call
        # MJR_* macros need rosconsole; roslib alone is not enough (sensor_hub).
        target_include_directories(${TEST_NAME} SYSTEM PRIVATE ${catkin_INCLUDE_DIRS})
        target_link_libraries(${TEST_NAME} gtest_main)
        target_link_libraries(${TEST_NAME}
          ${MJR_ROS1_ROSLIB_LIBRARY}
          ${MJR_ROS1_ROSCONSOLE_LIBRARY}
        )
      endif()
    endif()
    if(ROS_VERSION EQUAL 2)
      ament_target_dependencies(${TEST_NAME} ament_index_cpp rclcpp)
    endif()
  endif()
endfunction()

add_mujoco_ros_unit_test(viewer_geom_defaults_test SOURCES render/viewer_geom_defaults_test.cpp)
add_mujoco_ros_unit_test(viewer_registry_test SOURCES studio/viewer_registry_test.cpp)
add_mujoco_ros_unit_test(web_payload_test SOURCES studio/web_payload_test.cpp)
add_mujoco_ros_unit_test(web_model_store_test SOURCES studio/web_model_store_test.cpp)
add_mujoco_ros_unit_test(web_session_test SOURCES studio/web_session_test.cpp)
add_mujoco_ros_unit_test(web_asset_probe_test SOURCES studio/web_asset_probe_test.cpp)
add_mujoco_ros_unit_test(server_context_test SOURCES plugin_host/server_context_test.cpp)
add_mujoco_ros_unit_test(sensor_hub_test SOURCES plugin_host/sensor_hub_test.cpp)
add_mujoco_ros_unit_test(offscreen_transport_test SOURCES render/offscreen_transport_test.cpp)
add_mujoco_ros_unit_test(render_core_consumer_test SOURCES render/render_core_consumer_test.cpp)
if(ROS_VERSION EQUAL 1)
  # Run under rostest so a master is available for ros::init() and the
  # /rosout publisher registration. The gtest binary is built and launched
  # by rostest.
  add_rostest_gtest(ros1_plugin_adapter_test
    launch/ros1_plugin_adapter.test
    plugin_host/ros1_plugin_adapter_test.cpp
  )
  # This unit invokes ROS 1 APIs directly, so do not rely on transitive
  # linkage for them; mujoco_ros provides the ServerContext the plugin gets.
  target_link_libraries(ros1_plugin_adapter_test
    gtest_main
    mujoco_ros
    ${catkin_LIBRARIES}
    ${MJR_ROS1_ROSCONSOLE_LIBRARY}
    ${MJR_ROS1_ROSLIB_LIBRARY}
    mujoco::mujoco
    project_option
    project_warning
  )
  target_include_directories(ros1_plugin_adapter_test SYSTEM PRIVATE ${catkin_INCLUDE_DIRS})
  target_include_directories(ros1_plugin_adapter_test BEFORE PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../../mujoco_ros_testing_utils/include
  )
  target_compile_definitions(ros1_plugin_adapter_test PRIVATE
    TEST_RESOURCES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/resources"
  )
  target_include_directories(ros1_plugin_adapter_test PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/plugin_host
    ${MJR_NEXUS_TEST_MIDDLEWARE_DIR}
    ${PROJECT_SOURCE_DIR}/include
    ${GENERATED_HEADERS_DIR}
    ${mujoco_include_DIRS}
  )
  add_dependencies(ros1_plugin_adapter_test
    ${PROJECT_NAME}_gencfg
    ${${PROJECT_NAME}_EXPORTED_TARGETS}
    ${catkin_EXPORTED_TARGETS}
  )
endif()

if(ROS_VERSION EQUAL 2)
  # Host-owned camera publication through the ROS 2 sink, against a GPU-free render backend.
  ament_add_gtest(camera_stream_sink_test render/camera_stream_sink_test.cpp TIMEOUT 60)
  target_include_directories(camera_stream_sink_test PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/plugin_host
    ${MJR_NEXUS_TEST_MIDDLEWARE_DIR}
    ${MJR_NEXUS_TEST_RENDER_DIR}
  )
  target_link_libraries(camera_stream_sink_test ${PROJECT_NAME} project_option)
endif()

function(add_render_core_unit_test TEST_NAME TEST_SOURCE)
  if(ROS_VERSION EQUAL 1)
    catkin_add_gtest(${TEST_NAME} ${TEST_SOURCE})
  elseif(ROS_VERSION EQUAL 2)
    ament_add_gtest(${TEST_NAME} ${TEST_SOURCE})
  endif()
  if(TARGET ${TEST_NAME})
    target_include_directories(${TEST_NAME} BEFORE PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/../../mujoco_ros_testing_utils/include
    )
    target_include_directories(${TEST_NAME} PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/render
    )
    if(ROS_VERSION EQUAL 1)
      target_link_libraries(${TEST_NAME} gtest_main)
      # ROS 1 imported extras do not carry PUBLIC MJR_BUILD_TESTING from render_core.
      target_compile_definitions(${TEST_NAME} PRIVATE MJR_BUILD_TESTING=1)
    endif()
    target_link_libraries(${TEST_NAME}
      mujoco_nexus::mujoco_ros_render_core
      project_option
      project_warning
    )
  endif()
endfunction()

add_render_core_unit_test(render_demand_test render/render_demand_test.cpp)
add_render_core_unit_test(frame_boundary_test render/frame_boundary_test.cpp)
add_render_core_unit_test(render_core_test render/render_core_test.cpp)
if(TARGET render_core_test)
  target_include_directories(render_core_test PRIVATE ${PROJECT_SOURCE_DIR}/src ${GENERATED_HEADERS_DIR})
endif()

set(MJR_PRODUCTION_BINARIES $<TARGET_FILE:${PROJECT_NAME}> $<TARGET_FILE:mujoco_ros_studio> $<TARGET_FILE:mujoco_server>)
if(TARGET _mujoco_nexus_ros)
  list(APPEND MJR_PRODUCTION_BINARIES $<TARGET_FILE:_mujoco_nexus_ros>)
endif()
add_test(NAME production_has_no_mujoco_env_owner
  COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/studio/production_owner_audit.sh
    ${PROJECT_SOURCE_DIR}/include/mujoco_nexus/ros
    ${MJR_PRODUCTION_BINARIES}
)
set_tests_properties(production_has_no_mujoco_env_owner PROPERTIES TIMEOUT 30)
# The Studio host and RenderCore ship from mujoco_nexus.
add_test(NAME production_has_no_mujoco_env_owner_in_nexus
  COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/studio/production_owner_audit.sh
    ${PROJECT_SOURCE_DIR}/../mujoco_nexus/include/mujoco_nexus
    $<TARGET_FILE:mujoco_nexus::mujoco_nexus>
    $<TARGET_FILE:mujoco_nexus::mujoco_ros_render_core>
    $<TARGET_FILE:mujoco_nexus::mujoco_nexus_studio>
)
set_tests_properties(production_has_no_mujoco_env_owner_in_nexus PROPERTIES TIMEOUT 30)
add_test(NAME production_owner_audit_detects_owners
  COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/studio/production_owner_audit_selftest.sh
    ${CMAKE_CURRENT_SOURCE_DIR}/studio/production_owner_audit.sh
)
set_tests_properties(production_owner_audit_detects_owners PROPERTIES TIMEOUT 60)

# The C++ MujocoEnv test owner is gone. Fail if a build file or test source links, includes or names it again.
add_test(NAME no_mujoco_env_test_residuals
  COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/studio/env_residual_audit.sh ${PROJECT_SOURCE_DIR}/..
)
set_tests_properties(no_mujoco_env_test_residuals PROPERTIES TIMEOUT 60)
add_test(NAME no_mujoco_env_test_residuals_detects_links
  COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/studio/env_residual_audit_selftest.sh
    ${CMAKE_CURRENT_SOURCE_DIR}/studio/env_residual_audit.sh
)
set_tests_properties(no_mujoco_env_test_residuals_detects_links PROPERTIES TIMEOUT 60)

# Every service in the shared table must reach the host through the ControlApiGate (the shutdown answer and Drain).
add_test(NAME studio_service_table_uses_the_gate
  COMMAND python3 -I ${CMAKE_CURRENT_SOURCE_DIR}/studio/service_table_gate_audit.py
    ${PROJECT_SOURCE_DIR}/src/studio/studio_service_table.hpp
    ${PROJECT_SOURCE_DIR}/src/studio/ros_studio_server.cpp
)
add_test(NAME studio_service_table_gate_audit_detects_bypass
  COMMAND python3 -I ${CMAKE_CURRENT_SOURCE_DIR}/studio/service_table_gate_audit.py --selftest
)
set_tests_properties(studio_service_table_uses_the_gate studio_service_table_gate_audit_detects_bypass
  PROPERTIES TIMEOUT 30)

# A visible Studio needs an X display; headless (vulkan_software) needs a Vulkan driver instead. Studio persists its
# settings in $HOME/.mujoco.ini, so tests point HOME into the build tree.
set(MJR_STUDIO_TEST_HOME "${CMAKE_CURRENT_BINARY_DIR}/studio_home")
file(MAKE_DIRECTORY "${MJR_STUDIO_TEST_HOME}")

# launch_server brings up the Studio-hosted mujoco_server; /clock must follow Studio stepping.
# Camera e2e needs offscreen mjrf (OFFSCREEN=ON). With OFFSCREEN=OFF the server logs
# "render backend is disabled" and never publishes images.
if(NOT DEFINED OFFSCREEN)
  set(OFFSCREEN "ON")
endif()
if(ROS_VERSION EQUAL 1)
  foreach(UNPAUSE true false)
    add_rostest(launch/mujoco_server.test
      ARGS unpause:=${UNPAUSE} studio_home:=${MJR_STUDIO_TEST_HOME}
      DEPENDENCIES mujoco_server
    )
  endforeach()
  set(_mjr_studio_checks plugins)
  if(OFFSCREEN STREQUAL "ON")
    list(APPEND _mjr_studio_checks camera)
  endif()
  foreach(STUDIO_CHECK ${_mjr_studio_checks})
    add_rostest(launch/mujoco_server_${STUDIO_CHECK}.test
      ARGS studio_home:=${MJR_STUDIO_TEST_HOME}
      DEPENDENCIES mujoco_server mujoco_testplugin
    )
  endforeach()
elseif(ROS_VERSION EQUAL 2)
  add_launch_test(launch/mujoco_server.test.py
    TARGET mujoco_server_launch_test
    ARGS "studio_home:=${MJR_STUDIO_TEST_HOME}"
    TIMEOUT 120
  )
  if(OFFSCREEN STREQUAL "ON")
    add_launch_test(launch/mujoco_server_camera.test.py
      TARGET mujoco_server_camera_launch_test
      ARGS "studio_home:=${MJR_STUDIO_TEST_HOME}"
        "modelfile:=${CMAKE_CURRENT_SOURCE_DIR}/resources/studio_offscreen_world.xml"
      TIMEOUT 120
    )
  endif()
  add_launch_test(launch/mujoco_server_plugins.test.py
    TARGET mujoco_server_plugins_launch_test
    ARGS "studio_home:=${MJR_STUDIO_TEST_HOME}"
      "plugin_config:=${CMAKE_CURRENT_SOURCE_DIR}/launch/mujoco_server_plugins.params.yaml"
    TIMEOUT 120
  )
endif()

foreach(SIG INT TERM)
  add_test(NAME mujoco_server_exits_on_sig${SIG}
    COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/studio/signal_exit_test.sh ${ROS_VERSION}
      $<TARGET_FILE:mujoco_server> ${PROJECT_SOURCE_DIR}/assets/pendulum_world.xml ${SIG} 10
  )
  set_tests_properties(mujoco_server_exits_on_sig${SIG} PROPERTIES
    TIMEOUT 40
    ENVIRONMENT "HOME=${MJR_STUDIO_TEST_HOME}"
  )
endforeach()

# Configuration the Studio host cannot honor must stop the startup, not be dropped.
set(MJR_SERVER_MODEL "modelfile:=${PROJECT_SOURCE_DIR}/assets/pendulum_world.xml")
if(ROS_VERSION EQUAL 1)
  set(MJR_INITIAL_STATE_PARAM "initial_joint_positions/joint_map:={joint1: 0.1}")
  set(MJR_NOT_A_BOOL_ERROR "sim_time_rewind must be a bool")
else()
  set(MJR_INITIAL_STATE_PARAM "initial_joint_states/joint1:=0.1")
  set(MJR_NOT_A_BOOL_ERROR "expected [bool] got [string]")
endif()
set(MJR_REJECT_CASES wait_for_xml num_steps_with_unpause missing_model sim_time_rewind_not_bool topic_urdf_never_published)
set(MJR_REJECT_wait_for_xml "wait_for_xml is not supported" "wait_for_xml:=true")
# num_steps is a startup setting now; it steps a paused simulation, so combining it with unpause is refused.
set(MJR_REJECT_num_steps_with_unpause "cannot be combined with unpause" "num_steps:=1" "unpause:=true")
set(MJR_REJECT_missing_model "Failed to load model" "modelfile:=/does/not/exist.xml")
set(MJR_REJECT_sim_time_rewind_not_bool "${MJR_NOT_A_BOOL_ERROR}" "sim_time_rewind:=maybe")
# A topic URDF reaches the ROS description resolver (the file-only initial load would name a different reason).
set(MJR_REJECT_topic_urdf_never_published "timed out waiting for a message on topic" "urdf/source:=topic"
  "urdf/topic:=/mjr_test_never_published")
foreach(CASE ${MJR_REJECT_CASES})
  set(CASE_ARGS ${MJR_REJECT_${CASE}})
  if(NOT CASE STREQUAL "missing_model")
    list(APPEND CASE_ARGS "${MJR_SERVER_MODEL}")
  endif()
  add_test(NAME mujoco_server_rejects_${CASE}
    COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/studio/server_rejects_test.sh ${ROS_VERSION}
      $<TARGET_FILE:mujoco_server> ${CASE_ARGS}
  )
  set_tests_properties(mujoco_server_rejects_${CASE} PROPERTIES
    TIMEOUT 60
    ENVIRONMENT "HOME=${MJR_STUDIO_TEST_HOME}"
  )
endforeach()

# Every start names the sim time policy; enabling rewind warns.
set(MJR_TIME_LOG_CASES default rewind initial_joint_params)
set(MJR_TIME_LOG_default "sim_time_rewind disabled")
set(MJR_TIME_LOG_rewind "WARN: sim_time_rewind enabled" "sim_time_rewind:=true")
# Configured initial joint states no longer stop the start; the host says they wait for load_initial_joint_states.
set(MJR_TIME_LOG_initial_joint_params "initial joint states are configured" "${MJR_INITIAL_STATE_PARAM}")
foreach(CASE ${MJR_TIME_LOG_CASES})
  add_test(NAME mujoco_server_logs_sim_time_${CASE}
    COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/studio/server_startup_log_test.sh ${ROS_VERSION}
      $<TARGET_FILE:mujoco_server> ${MJR_TIME_LOG_${CASE}} "${MJR_SERVER_MODEL}"
  )
  set_tests_properties(mujoco_server_logs_sim_time_${CASE} PROPERTIES
    TIMEOUT 60
    ENVIRONMENT "HOME=${MJR_STUDIO_TEST_HOME}"
  )
endforeach()

if(ROS_VERSION EQUAL 1)
  catkin_add_gtest(studio_sim_control_test studio/studio_sim_control_test.cpp TIMEOUT 60)
  target_link_libraries(studio_sim_control_test gtest_main)
elseif(ROS_VERSION EQUAL 2)
  ament_add_gtest(studio_sim_control_test studio/studio_sim_control_test.cpp TIMEOUT 60)
endif()
if(TARGET studio_sim_control_test)
  target_compile_features(studio_sim_control_test PRIVATE cxx_std_20)
  target_compile_definitions(studio_sim_control_test PRIVATE
    TEST_MODEL_FILE="${PROJECT_SOURCE_DIR}/assets/pendulum_world.xml"
    TEST_STUDIO_HOME="${MJR_STUDIO_TEST_HOME}"
  )
  target_link_libraries(studio_sim_control_test mujoco::studio project_option)
endif()

if(ROS_VERSION EQUAL 1)
  catkin_add_gtest(studio_web_ui_port_test studio/studio_web_ui_port_test.cpp TIMEOUT 60)
  target_link_libraries(studio_web_ui_port_test gtest_main)
elseif(ROS_VERSION EQUAL 2)
  ament_add_gtest(studio_web_ui_port_test studio/studio_web_ui_port_test.cpp TIMEOUT 60)
endif()
if(TARGET studio_web_ui_port_test)
  target_link_libraries(studio_web_ui_port_test mujoco::studio project_option)
  # web_ui_port.h uses C++20 std::span; the test uses std::latch.
  set_target_properties(studio_web_ui_port_test PROPERTIES CXX_STANDARD 20)
endif()

if(ROS_VERSION EQUAL 1)
  catkin_add_gtest(studio_viewer_ui_context_test studio/studio_viewer_ui_context_test.cpp TIMEOUT 180)
  target_link_libraries(studio_viewer_ui_context_test gtest_main)
elseif(ROS_VERSION EQUAL 2)
  ament_add_gtest(studio_viewer_ui_context_test studio/studio_viewer_ui_context_test.cpp TIMEOUT 180)
endif()
if(TARGET studio_viewer_ui_context_test)
  target_compile_definitions(studio_viewer_ui_context_test PRIVATE
    TEST_MODEL_FILE="${PROJECT_SOURCE_DIR}/assets/pendulum_world.xml"
    TEST_STUDIO_HOME="${MJR_STUDIO_TEST_HOME}"
    TEST_APP_SOURCE="${PROJECT_SOURCE_DIR}/../mujoco_studio/library/studio/app.cc"
  )
  # studio/app.h reaches SDL and Dear ImGui headers; the test uses imgui.h for ImGuiKey values only.
  target_include_directories(studio_viewer_ui_context_test PRIVATE
    ${MUJOCO_DIR}/include
    ${MUJOCO_DIR}/include/SDL2
  )
  target_link_libraries(studio_viewer_ui_context_test mujoco::studio project_option)
  # web_ui_port.h uses C++20 std::span.
  target_compile_features(studio_viewer_ui_context_test PRIVATE cxx_std_20)
endif()

if(ROS_VERSION EQUAL 1)
  catkin_add_gtest(studio_id_bounds_test studio/studio_id_bounds_test.cpp TIMEOUT 60)
  target_link_libraries(studio_id_bounds_test gtest_main)
elseif(ROS_VERSION EQUAL 2)
  ament_add_gtest(studio_id_bounds_test studio/studio_id_bounds_test.cpp TIMEOUT 60)
endif()
if(TARGET studio_id_bounds_test)
  target_link_libraries(studio_id_bounds_test mujoco::studio project_option)
  target_compile_definitions(studio_id_bounds_test PRIVATE
    TEST_STUDIO_APP_SOURCE="${PROJECT_SOURCE_DIR}/../mujoco_studio/library/studio/app.cc"
  )
  # Studio headers (spec_editor.h) use C++20 std::span.
  set_target_properties(studio_id_bounds_test PROPERTIES CXX_STANDARD 20)
endif()

if(ROS_VERSION EQUAL 1)
  catkin_add_gtest(studio_filament_feature_level_test studio/studio_filament_feature_level_test.cpp TIMEOUT 60)
  target_link_libraries(studio_filament_feature_level_test gtest_main)
elseif(ROS_VERSION EQUAL 2)
  ament_add_gtest(studio_filament_feature_level_test studio/studio_filament_feature_level_test.cpp TIMEOUT 60)
endif()
if(TARGET studio_filament_feature_level_test)
  target_include_directories(studio_filament_feature_level_test PRIVATE
    ${PROJECT_SOURCE_DIR}/../mujoco_studio/library/src
  )
  target_link_libraries(studio_filament_feature_level_test project_option)
endif()

if(ROS_VERSION EQUAL 1)
  catkin_add_gtest(studio_adapter_test studio/studio_adapter_test.cpp TIMEOUT 60)
  target_link_libraries(studio_adapter_test gtest_main)
elseif(ROS_VERSION EQUAL 2)
  ament_add_gtest(studio_adapter_test studio/studio_adapter_test.cpp TIMEOUT 60)
endif()
if(TARGET studio_adapter_test)
  target_compile_definitions(studio_adapter_test PRIVATE
    TEST_MODEL_FILE="${PROJECT_SOURCE_DIR}/assets/pendulum_world.xml"
    TEST_STUDIO_HOME="${MJR_STUDIO_TEST_HOME}"
    TEST_STUDIO_APP_SOURCE="${PROJECT_SOURCE_DIR}/../mujoco_studio/library/studio/app.cc"
    TEST_STUDIO_LAUNCHER_SOURCE="${PROJECT_SOURCE_DIR}/../mujoco_studio/library/studio/launcher.cc"
  )
  target_link_libraries(studio_adapter_test mujoco_nexus::mujoco_nexus_studio mujoco::studio project_option)
  # Studio headers (spec_editor.h) use C++20 std::span.
  set_target_properties(studio_adapter_test PROPERTIES CXX_STANDARD 20)
endif()

if(ROS_VERSION EQUAL 1)
  catkin_add_gtest(studio_spec_editor_recompile_test studio/studio_spec_editor_recompile_test.cpp TIMEOUT 120)
  target_link_libraries(studio_spec_editor_recompile_test gtest_main)
elseif(ROS_VERSION EQUAL 2)
  ament_add_gtest(studio_spec_editor_recompile_test studio/studio_spec_editor_recompile_test.cpp TIMEOUT 120)
endif()
if(TARGET studio_spec_editor_recompile_test)
  target_compile_definitions(studio_spec_editor_recompile_test PRIVATE
    TEST_STUDIO_HOME="${MJR_STUDIO_TEST_HOME}"
  )
  target_include_directories(studio_spec_editor_recompile_test PRIVATE
    ${MUJOCO_DIR}/include
    ${MUJOCO_DIR}/include/SDL2
  )
  target_link_libraries(studio_spec_editor_recompile_test mujoco_nexus::mujoco_nexus_studio mujoco::studio project_option)
  target_compile_features(studio_spec_editor_recompile_test PRIVATE cxx_std_20)
endif()

if(ROS_VERSION EQUAL 1)
  catkin_add_gtest(studio_attach_detach_test studio/studio_attach_detach_test.cpp TIMEOUT 120)
  target_link_libraries(studio_attach_detach_test gtest_main)
elseif(ROS_VERSION EQUAL 2)
  ament_add_gtest(studio_attach_detach_test studio/studio_attach_detach_test.cpp TIMEOUT 120)
endif()
if(TARGET studio_attach_detach_test)
  target_compile_definitions(studio_attach_detach_test PRIVATE
    TEST_STUDIO_HOME="${MJR_STUDIO_TEST_HOME}"
    TEST_RESOURCES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/resources"
  )
  target_include_directories(studio_attach_detach_test PRIVATE
    ${MUJOCO_DIR}/include
    ${MUJOCO_DIR}/include/SDL2
  )
  target_link_libraries(studio_attach_detach_test mujoco_nexus::mujoco_nexus_studio mujoco::studio project_option)
  target_compile_features(studio_attach_detach_test PRIVATE cxx_std_20)
endif()

if(ROS_VERSION EQUAL 1)
  catkin_add_gtest(studio_ros_api_test studio/studio_ros_api_test.cpp TIMEOUT 180)
  target_link_libraries(studio_ros_api_test gtest_main)
elseif(ROS_VERSION EQUAL 2)
  ament_add_gtest(studio_ros_api_test studio/studio_ros_api_test.cpp TIMEOUT 180)
endif()
if(TARGET studio_ros_api_test)
  target_compile_definitions(studio_ros_api_test PRIVATE
    TEST_STUDIO_HOME="${MJR_STUDIO_TEST_HOME}"
  )
  target_include_directories(studio_ros_api_test PRIVATE
    ${PROJECT_SOURCE_DIR}/include
    ${GENERATED_HEADERS_DIR}
    ${MUJOCO_DIR}/include
    ${MUJOCO_DIR}/include/SDL2
  )
  target_link_libraries(studio_ros_api_test ${PROJECT_NAME} mujoco_nexus::mujoco_nexus_studio mujoco::studio project_option)
  target_compile_features(studio_ros_api_test PRIVATE cxx_std_20)
endif()

if(ROS_VERSION EQUAL 1)
  catkin_add_gtest(studio_reload_world_test studio/studio_reload_world_test.cpp TIMEOUT 120)
  target_link_libraries(studio_reload_world_test gtest_main)
elseif(ROS_VERSION EQUAL 2)
  ament_add_gtest(studio_reload_world_test studio/studio_reload_world_test.cpp TIMEOUT 120)
endif()
if(TARGET studio_reload_world_test)
  target_compile_definitions(studio_reload_world_test PRIVATE
    TEST_STUDIO_HOME="${MJR_STUDIO_TEST_HOME}"
    TEST_RESOURCES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/resources"
  )
  target_include_directories(studio_reload_world_test PRIVATE
    ${PROJECT_SOURCE_DIR}/include
    ${GENERATED_HEADERS_DIR}
    ${MUJOCO_DIR}/include
    ${MUJOCO_DIR}/include/SDL2
  )
  target_link_libraries(studio_reload_world_test ${PROJECT_NAME} mujoco_nexus::mujoco_nexus_studio mujoco::studio project_option)
  target_compile_features(studio_reload_world_test PRIVATE cxx_std_20)
endif()

if(ROS_VERSION EQUAL 1)
  catkin_add_gtest(studio_string_load_test studio/studio_string_load_test.cpp TIMEOUT 120)
  target_link_libraries(studio_string_load_test gtest_main)
elseif(ROS_VERSION EQUAL 2)
  ament_add_gtest(studio_string_load_test studio/studio_string_load_test.cpp TIMEOUT 120)
endif()
if(TARGET studio_string_load_test)
  target_compile_definitions(studio_string_load_test PRIVATE
    TEST_STUDIO_HOME="${MJR_STUDIO_TEST_HOME}"
  )
  target_include_directories(studio_string_load_test PRIVATE
    ${PROJECT_SOURCE_DIR}/include
    ${GENERATED_HEADERS_DIR}
    ${MUJOCO_DIR}/include
    ${MUJOCO_DIR}/include/SDL2
  )
  target_link_libraries(studio_string_load_test ${PROJECT_NAME} mujoco_nexus::mujoco_nexus_studio mujoco::studio project_option)
  target_compile_features(studio_string_load_test PRIVATE cxx_std_20)
endif()

if(ROS_VERSION EQUAL 1)
  catkin_add_gtest(studio_body_geom_edit_test studio/studio_body_geom_edit_test.cpp TIMEOUT 120)
  target_link_libraries(studio_body_geom_edit_test gtest_main)
elseif(ROS_VERSION EQUAL 2)
  ament_add_gtest(studio_body_geom_edit_test studio/studio_body_geom_edit_test.cpp TIMEOUT 120)
endif()
if(TARGET studio_body_geom_edit_test)
  target_compile_definitions(studio_body_geom_edit_test PRIVATE
    TEST_STUDIO_HOME="${MJR_STUDIO_TEST_HOME}"
  )
  target_include_directories(studio_body_geom_edit_test PRIVATE
    ${PROJECT_SOURCE_DIR}/include
    ${GENERATED_HEADERS_DIR}
    ${MUJOCO_DIR}/include
    ${MUJOCO_DIR}/include/SDL2
  )
  target_link_libraries(studio_body_geom_edit_test ${PROJECT_NAME} mujoco_nexus::mujoco_nexus_studio mujoco::studio project_option)
  target_compile_features(studio_body_geom_edit_test PRIVATE cxx_std_20)
endif()

if(ROS_VERSION EQUAL 1)
  catkin_add_gtest(studio_eq_constraint_test studio/studio_eq_constraint_test.cpp TIMEOUT 120)
  target_link_libraries(studio_eq_constraint_test gtest_main)
elseif(ROS_VERSION EQUAL 2)
  ament_add_gtest(studio_eq_constraint_test studio/studio_eq_constraint_test.cpp TIMEOUT 120)
endif()
if(TARGET studio_eq_constraint_test)
  target_compile_definitions(studio_eq_constraint_test PRIVATE
    TEST_STUDIO_HOME="${MJR_STUDIO_TEST_HOME}"
  )
  target_include_directories(studio_eq_constraint_test PRIVATE
    ${PROJECT_SOURCE_DIR}/include
    ${GENERATED_HEADERS_DIR}
    ${MUJOCO_DIR}/include
    ${MUJOCO_DIR}/include/SDL2
  )
  target_link_libraries(studio_eq_constraint_test ${PROJECT_NAME} mujoco_nexus::mujoco_nexus_studio mujoco::studio project_option)
  target_compile_features(studio_eq_constraint_test PRIVATE cxx_std_20)
endif()

if(ROS_VERSION EQUAL 1)
  catkin_add_gtest(studio_initial_joint_states_test studio/studio_initial_joint_states_test.cpp TIMEOUT 120)
  target_link_libraries(studio_initial_joint_states_test gtest_main)
elseif(ROS_VERSION EQUAL 2)
  ament_add_gtest(studio_initial_joint_states_test studio/studio_initial_joint_states_test.cpp TIMEOUT 120)
endif()
if(TARGET studio_initial_joint_states_test)
  target_compile_definitions(studio_initial_joint_states_test PRIVATE
    TEST_STUDIO_HOME="${MJR_STUDIO_TEST_HOME}"
  )
  target_include_directories(studio_initial_joint_states_test PRIVATE
    ${PROJECT_SOURCE_DIR}/include
    ${GENERATED_HEADERS_DIR}
    ${MUJOCO_DIR}/include
    ${MUJOCO_DIR}/include/SDL2
  )
  target_link_libraries(studio_initial_joint_states_test ${PROJECT_NAME} mujoco_nexus::mujoco_nexus_studio mujoco::studio project_option)
  target_compile_features(studio_initial_joint_states_test PRIVATE cxx_std_20)
endif()

if(ROS_VERSION EQUAL 1)
  catkin_add_gtest(studio_lazy_spec_test studio/studio_lazy_spec_test.cpp TIMEOUT 120)
  target_link_libraries(studio_lazy_spec_test gtest_main)
elseif(ROS_VERSION EQUAL 2)
  ament_add_gtest(studio_lazy_spec_test studio/studio_lazy_spec_test.cpp TIMEOUT 120)
endif()
if(TARGET studio_lazy_spec_test)
  target_compile_definitions(studio_lazy_spec_test PRIVATE
    TEST_STUDIO_HOME="${MJR_STUDIO_TEST_HOME}"
    TEST_RESOURCES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/resources"
  )
  target_include_directories(studio_lazy_spec_test PRIVATE
    ${PROJECT_SOURCE_DIR}/include
    ${GENERATED_HEADERS_DIR}
    ${MUJOCO_DIR}/include
    ${MUJOCO_DIR}/include/SDL2
  )
  target_link_libraries(studio_lazy_spec_test ${PROJECT_NAME} mujoco_nexus::mujoco_nexus_studio mujoco::studio project_option)
  target_compile_features(studio_lazy_spec_test PRIVATE cxx_std_20)
endif()

if(ROS_VERSION EQUAL 1)
  catkin_add_gtest(web_viewer_listener_test studio/web_viewer_listener_test.cpp TIMEOUT 120)
  target_link_libraries(web_viewer_listener_test gtest_main)
elseif(ROS_VERSION EQUAL 2)
  ament_add_gtest(web_viewer_listener_test studio/web_viewer_listener_test.cpp TIMEOUT 120)
endif()
if(TARGET web_viewer_listener_test)
  target_link_libraries(web_viewer_listener_test mujoco_nexus::mujoco_nexus_studio mujoco::studio ZLIB::ZLIB Boost::headers project_option)
  # studio/web/web_ui_port.h uses C++20 std::span.
  target_compile_features(web_viewer_listener_test PRIVATE cxx_std_20)
endif()

if(ROS_VERSION EQUAL 1)
  catkin_add_gtest(studio_offscreen_test studio/studio_offscreen_test.cpp TIMEOUT 60)
  target_link_libraries(studio_offscreen_test gtest_main)
elseif(ROS_VERSION EQUAL 2)
  ament_add_gtest(studio_offscreen_test studio/studio_offscreen_test.cpp TIMEOUT 60)
endif()
if(TARGET studio_offscreen_test)
  target_compile_definitions(studio_offscreen_test PRIVATE
    TEST_MODEL_FILE="${CMAKE_CURRENT_SOURCE_DIR}/resources/studio_offscreen_world.xml"
    TEST_STUDIO_HOME="${MJR_STUDIO_TEST_HOME}"
  )
  target_link_libraries(studio_offscreen_test mujoco_nexus::mujoco_nexus_studio mujoco::studio project_option)
endif()

if(ROS_VERSION EQUAL 1)
  catkin_add_gtest(web_frame_test studio/web_frame_test.cpp TIMEOUT 120)
  target_link_libraries(web_frame_test gtest_main)
elseif(ROS_VERSION EQUAL 2)
  ament_add_gtest(web_frame_test studio/web_frame_test.cpp TIMEOUT 120)
endif()
if(TARGET web_frame_test)
  target_compile_definitions(web_frame_test PRIVATE
    TEST_MODEL_FILE="${PROJECT_SOURCE_DIR}/assets/pendulum_world.xml"
    TEST_STUDIO_HOME="${MJR_STUDIO_TEST_HOME}"
  )
  # imgui.h for ImGuiKey values only.
  target_include_directories(web_frame_test PRIVATE
    ${MJR_NEXUS_STUDIO_WEB_DIR}
    ${MUJOCO_DIR}/include
  )
  target_link_libraries(web_frame_test mujoco_nexus::mujoco_nexus_studio mujoco::studio ZLIB::ZLIB project_option)
  # studio/web/web_ui_port.h uses C++20 std::span.
  target_compile_features(web_frame_test PRIVATE cxx_std_20)
endif()

if(ROS_VERSION EQUAL 1)
  catkin_add_gtest(studio_server_embed_test studio/studio_server_embed_test.cpp TIMEOUT 180)
  target_link_libraries(studio_server_embed_test gtest_main)
elseif(ROS_VERSION EQUAL 2)
  ament_add_gtest(studio_server_embed_test studio/studio_server_embed_test.cpp TIMEOUT 180)
endif()
if(TARGET studio_server_embed_test)
  target_include_directories(studio_server_embed_test PRIVATE
    ${PROJECT_SOURCE_DIR}/src/studio
    ${CMAKE_CURRENT_SOURCE_DIR}/plugin_host
    ${MJR_NEXUS_TEST_MIDDLEWARE_DIR}
    ${MJR_NEXUS_STUDIO_WEB_DIR}
    ${MUJOCO_DIR}/include
  )
  target_compile_definitions(studio_server_embed_test PRIVATE
    TEST_MODEL_FILE="${PROJECT_SOURCE_DIR}/assets/pendulum_world.xml"
    TEST_RESOURCES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/resources"
    TEST_STUDIO_HOME="${MJR_STUDIO_TEST_HOME}"
  )
  target_link_libraries(studio_server_embed_test mujoco_ros_studio Boost::headers ZLIB::ZLIB project_option)
endif()

# The in-process ROS embed harness (ROS 2 only).
if(ROS_VERSION EQUAL 2)
  ament_add_gtest(studio_ros_harness_test studio/studio_ros_harness_test.cpp TIMEOUT 120)
  target_include_directories(studio_ros_harness_test PRIVATE
    ${PROJECT_SOURCE_DIR}/../mujoco_ros_testing_utils/include
  )
  target_compile_definitions(studio_ros_harness_test PRIVATE
    TEST_MODEL_FILE="${PROJECT_SOURCE_DIR}/assets/pendulum_world.xml"
    TEST_STUDIO_HOME="${MJR_STUDIO_TEST_HOME}"
  )
  target_link_libraries(studio_ros_harness_test mujoco_ros_studio_test_support project_option)
endif()

# Reads the web viewer parameters through the flavor's real parameter reader. ROS 1 needs a master for parameters.
if(ROS_VERSION EQUAL 1)
  add_rostest_gtest(web_params_test launch/web_params_test.test studio/web_params_test.cpp)
  target_link_libraries(web_params_test gtest_main ${catkin_LIBRARIES})
  target_include_directories(web_params_test SYSTEM PRIVATE ${catkin_INCLUDE_DIRS})
elseif(ROS_VERSION EQUAL 2)
  ament_add_gtest(web_params_test studio/web_params_test.cpp TIMEOUT 60)
endif()
if(TARGET web_params_test)
  target_include_directories(web_params_test PRIVATE ${PROJECT_SOURCE_DIR}/src/studio)
  target_link_libraries(web_params_test mujoco_ros_studio project_option)
endif()

if(ROS_VERSION EQUAL 1)
  catkin_add_gtest(initial_load_test studio/initial_load_test.cpp TIMEOUT 60)
  target_link_libraries(initial_load_test gtest_main)
elseif(ROS_VERSION EQUAL 2)
  ament_add_gtest(initial_load_test studio/initial_load_test.cpp TIMEOUT 60)
endif()
if(TARGET initial_load_test)
  target_include_directories(initial_load_test PRIVATE ${PROJECT_SOURCE_DIR}/include ${GENERATED_HEADERS_DIR})
  target_compile_definitions(initial_load_test PRIVATE
    TEST_RESOURCES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/resources"
  )
  target_link_libraries(initial_load_test ${PROJECT_NAME} mujoco_nexus::mujoco_nexus_studio mujoco::studio project_option)
endif()

if(ROS_VERSION EQUAL 1)
  catkin_add_gtest(description_prepare_test studio/description_prepare_test.cpp TIMEOUT 60)
  target_link_libraries(description_prepare_test gtest_main)
elseif(ROS_VERSION EQUAL 2)
  ament_add_gtest(description_prepare_test studio/description_prepare_test.cpp TIMEOUT 60)
endif()
if(TARGET description_prepare_test)
  target_include_directories(description_prepare_test PRIVATE ${PROJECT_SOURCE_DIR}/include ${GENERATED_HEADERS_DIR})
  target_compile_definitions(description_prepare_test PRIVATE
    TEST_RESOURCES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/resources"
  )
  target_link_libraries(description_prepare_test ${PROJECT_NAME} mujoco_nexus::mujoco_nexus_studio mujoco::studio project_option)
endif()

if(ROS_VERSION EQUAL 1)
  catkin_add_gtest(dropped_model_test studio/dropped_model_test.cpp TIMEOUT 60)
  target_link_libraries(dropped_model_test gtest_main)
elseif(ROS_VERSION EQUAL 2)
  ament_add_gtest(dropped_model_test studio/dropped_model_test.cpp TIMEOUT 60)
endif()
if(TARGET dropped_model_test)
  target_include_directories(dropped_model_test PRIVATE ${PROJECT_SOURCE_DIR}/include ${GENERATED_HEADERS_DIR})
  target_compile_definitions(dropped_model_test PRIVATE
    TEST_RESOURCES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/resources"
  )
  target_link_libraries(dropped_model_test ${PROJECT_NAME} mujoco_nexus::mujoco_nexus_studio mujoco::studio project_option)
endif()

if(ROS_VERSION EQUAL 1)
  catkin_add_gtest(ros_package_resolver_test studio/ros_package_resolver_test.cpp TIMEOUT 60)
  target_link_libraries(ros_package_resolver_test gtest_main)
elseif(ROS_VERSION EQUAL 2)
  ament_add_gtest(ros_package_resolver_test studio/ros_package_resolver_test.cpp TIMEOUT 60)
endif()
if(TARGET ros_package_resolver_test)
  target_include_directories(ros_package_resolver_test PRIVATE ${PROJECT_SOURCE_DIR}/include)
  target_link_libraries(ros_package_resolver_test mujoco_ros_studio project_option)
endif()

# Topic sources need a ROS 2 graph; the ROS 1 twin has no test here because rostest needs a master.
if(ROS_VERSION EQUAL 2)
  ament_add_gtest(description_source_resolve_test studio/description_source_resolve_test.cpp TIMEOUT 60)
  target_include_directories(description_source_resolve_test PRIVATE ${PROJECT_SOURCE_DIR}/include ${GENERATED_HEADERS_DIR})
  target_compile_definitions(description_source_resolve_test PRIVATE
    TEST_RESOURCES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/resources"
  )
  target_link_libraries(description_source_resolve_test ${PROJECT_NAME} mujoco_nexus::mujoco_nexus_studio mujoco::studio project_option)
endif()

if(ROS_VERSION EQUAL 1)
  add_test(NAME installed_export_uses_workspace_mujoco_prefix
    COMMAND ${CMAKE_COMMAND}
      -DEXPORT_FILE=${CMAKE_INSTALL_PREFIX}/${CATKIN_PACKAGE_SHARE_DESTINATION}/cmake/mujoco_ros-extras.cmake
      -DEXPECTED_MUJOCO_PREFIX=${CMAKE_INSTALL_PREFIX}
      -P ${PROJECT_SOURCE_DIR}/cmake/installed_export_path_test.cmake
  )
  set_tests_properties(installed_export_uses_workspace_mujoco_prefix PROPERTIES TIMEOUT 30)
endif()

add_test(NAME mujoco_nexus_link_boundary
  COMMAND ${CMAKE_COMMAND}
    "-DNEXUS_LIBRARY=$<TARGET_FILE:mujoco_nexus::mujoco_nexus>"
    "-DNEXUS_INTERFACE_LINKS=$<TARGET_PROPERTY:mujoco_nexus::mujoco_nexus,INTERFACE_LINK_LIBRARIES>"
    -P ${CMAKE_CURRENT_SOURCE_DIR}/nexus_link_boundary_test.cmake
)
set_tests_properties(mujoco_nexus_link_boundary PROPERTIES TIMEOUT 30)
foreach(_nexus_lib mujoco_ros_render_core mujoco_nexus_studio)
  add_test(NAME ${_nexus_lib}_link_boundary
    COMMAND ${CMAKE_COMMAND}
      "-DNEXUS_LIBRARY=$<TARGET_FILE:mujoco_nexus::${_nexus_lib}>"
      "-DNEXUS_INTERFACE_LINKS=$<TARGET_PROPERTY:mujoco_nexus::${_nexus_lib},INTERFACE_LINK_LIBRARIES>"
      -P ${CMAKE_CURRENT_SOURCE_DIR}/nexus_link_boundary_test.cmake
  )
  set_tests_properties(${_nexus_lib}_link_boundary PROPERTIES TIMEOUT 30)
endforeach()

# ROS_LIB_DIR must be this package's lib dir (not a merge-install prefix shared with nexus).
add_test(NAME NexusStagesStudioLibrary
  COMMAND ${CMAKE_COMMAND}
    "-DNEXUS_LIB_DIR=$<TARGET_FILE_DIR:mujoco_nexus::mujoco_nexus>"
    "-DROS_LIB_DIR=$<TARGET_FILE_DIR:${PROJECT_NAME}>"
    -P ${CMAKE_CURRENT_SOURCE_DIR}/nexus_stages_studio_test.cmake
)
set_tests_properties(NexusStagesStudioLibrary PROPERTIES TIMEOUT 60)

# File-sourced description bundle on the in-process ROS Simulation Server (StudioRosHarness); ROS 2 only.
if(ROS_VERSION EQUAL 2)
  ament_add_gtest(description_bundle_integration_test description/description_bundle_integration_test.cpp TIMEOUT 120)
  target_include_directories(description_bundle_integration_test PRIVATE
    ${PROJECT_SOURCE_DIR}/../mujoco_ros_testing_utils/include
  )
  target_compile_definitions(description_bundle_integration_test PRIVATE
    TEST_RESOURCES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/resources"
    TEST_STUDIO_HOME="${MJR_STUDIO_TEST_HOME}"
  )
  target_link_libraries(description_bundle_integration_test mujoco_ros_studio_test_support project_option)
endif()

add_subdirectory(test_plugin)

if(ROS_VERSION EQUAL 2)
  # Forward pluginlib export vars from this directory to top-level scope.
  set(__PLUGINLIB_PLUGIN_CATEGORIES "${__PLUGINLIB_PLUGIN_CATEGORIES}" PARENT_SCOPE)
  set(__PLUGINLIB_CATEGORY_CONTENT__mujoco_ros "${__PLUGINLIB_CATEGORY_CONTENT__mujoco_ros}" PARENT_SCOPE)
endif()

# The product plugin and camera e2e suites run the ROS Simulation Server in-process (StudioRosHarness); Studio is
# ROS 2 only, so there is no ROS 1 build of them.
if(ROS_VERSION EQUAL 2)
  # The plugin node's own parameters come from a parameter file, as a launch file would give them.
  ament_add_gtest(mujoco_ros_plugin_test plugin_host/mujoco_ros_plugin_test.cpp TIMEOUT 180)
  target_include_directories(mujoco_ros_plugin_test PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${PROJECT_SOURCE_DIR}/../mujoco_ros_testing_utils/include
  )
  target_compile_definitions(mujoco_ros_plugin_test PRIVATE
    TEST_STUDIO_HOME="${MJR_STUDIO_TEST_HOME}"
    TEST_PLUGIN_PARAMS_FILE="${CMAKE_CURRENT_SOURCE_DIR}/resources/test_plugin.params.yaml"
  )
  target_link_libraries(mujoco_ros_plugin_test
    ${PROJECT_NAME} mujoco_ros_studio_test_support mujoco_testplugin project_option project_warning
  )
  ament_target_dependencies(mujoco_ros_plugin_test ament_index_cpp mujoco_ros_msgs rcl_interfaces rclcpp)

  ament_add_gtest(mujoco_render_test render/mujoco_render_test.cpp TIMEOUT 240)
  target_include_directories(mujoco_render_test PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${PROJECT_SOURCE_DIR}/../mujoco_ros_testing_utils/include
  )
  target_compile_definitions(mujoco_render_test PRIVATE
    TEST_STUDIO_HOME="${MJR_STUDIO_TEST_HOME}"
    TEST_RESOURCES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/resources"
  )
  target_link_libraries(mujoco_render_test
    ${PROJECT_NAME} mujoco_ros_studio_test_support mujoco_testplugin project_option project_warning
  )
  ament_target_dependencies(mujoco_render_test ament_index_cpp mujoco_ros_msgs rclcpp sensor_msgs)
endif()

# The bindings host Studio in-process, so they share the Studio test HOME.
if(BUILD_PYTHON_BINDINGS)
  set(MJR_PYTHON_TESTS python_bindings python_bindings_config python_bindings_plugin
    description_converter_bindings)
  if(ROS_VERSION EQUAL 1)
    foreach(PY_TEST ${MJR_PYTHON_TESTS})
      add_rostest(launch/${PY_TEST}.test ARGS studio_home:=${MJR_STUDIO_TEST_HOME})
    endforeach()
    # rostest runs /usr/bin/python3; the MuJoCo pip package often lives in a venv site-packages.
    find_path(MJR_MUJOCO_PYTHON_DIR NAMES mujoco/__init__.py
      PATHS
        "$ENV{HOME}/.venv/lib/python3.12/site-packages"
        "$ENV{HOME}/.venv/lib/python3.11/site-packages"
        /usr/lib/python3/dist-packages
      NO_DEFAULT_PATH
    )
    if(MJR_MUJOCO_PYTHON_DIR)
      get_property(_mjr_py_tests DIRECTORY PROPERTY TESTS)
      foreach(_t IN LISTS _mjr_py_tests)
        if(_t MATCHES "rostest.*(python_bindings|description_converter_bindings)")
          set_property(TEST ${_t} APPEND PROPERTY ENVIRONMENT
            "PYTHONPATH=${MJR_MUJOCO_PYTHON_DIR}:$ENV{PYTHONPATH}")
        endif()
      endforeach()
    endif()
  elseif(ROS_VERSION EQUAL 2)
    foreach(PY_TEST ${MJR_PYTHON_TESTS})
      add_launch_test(launch/${PY_TEST}.test.py
        TARGET ${PY_TEST}_test
        ARGS
          "test_script:=${CMAKE_CURRENT_SOURCE_DIR}/python/${PY_TEST}_test.py"
          "python_module_path:=$<TARGET_FILE_DIR:_mujoco_nexus_ros>"
          "python_package_path:=${PROJECT_SOURCE_DIR}/python/src"
          "studio_home:=${MJR_STUDIO_TEST_HOME}"
        TIMEOUT 120
      )
      if(TARGET ${PY_TEST}_test)
        add_dependencies(${PY_TEST}_test _mujoco_nexus_ros mujoco_testplugin)
      endif()
    endforeach()
  endif()
endif()

# Lavapipe cannot host many Filament Studio Apps at once; share one GPU lock across those
# hosts. ROS 1 catkin/rostest ctest names are prefixed (_ctest_<pkg>_gtest_<name>,
# _ctest_<pkg>_rostest_...), so match by substring against DIRECTORY TESTS — exact
# `if(TEST short_name)` never fires on ROS 1 and left Studio suites unlocked.
set(_mjr_filament_lock_needles
  studio_sim_control_test
  studio_viewer_ui_context_test
  studio_filament_feature_level_test
  studio_adapter_test
  studio_spec_editor_recompile_test
  studio_attach_detach_test
  studio_ros_api_test
  studio_reload_world_test
  studio_string_load_test
  studio_body_geom_edit_test
  studio_eq_constraint_test
  studio_initial_joint_states_test
  studio_lazy_spec_test
  studio_offscreen_test
  studio_server_embed_test
  studio_ros_harness_test
  web_viewer_listener_test
  web_frame_test
  mujoco_render_test
  mujoco_ros_plugin_test
  mujoco_server_launch_test
  mujoco_server_camera_launch_test
  mujoco_server_plugins_launch_test
  mujoco_server_
  python_bindings
  description_converter_bindings
  description_bundle_integration_test
)
# Default ROS_DOMAIN_ID=0 is shared: parallel servers mix /clock and service replies.
set(_mjr_ros_graph_lock_needles
  mujoco_server_launch_test
  mujoco_server_camera_launch_test
  mujoco_server_plugins_launch_test
  studio_server_embed_test
  studio_ros_harness_test
  mujoco_ros_plugin_test
  mujoco_render_test
  python_bindings
  server_context_test
  camera_stream_sink_test
  description_source_resolve_test
  mujoco_server_
  description_bundle_integration_test
)
get_property(_mjr_dir_tests DIRECTORY PROPERTY TESTS)
foreach(_t IN LISTS _mjr_dir_tests)
  foreach(_needle IN LISTS _mjr_filament_lock_needles)
    if(_t MATCHES "${_needle}")
      set_property(TEST ${_t} APPEND PROPERTY RESOURCE_LOCK filament_vulkan)
      break()
    endif()
  endforeach()
  foreach(_needle IN LISTS _mjr_ros_graph_lock_needles)
    if(_t MATCHES "${_needle}")
      set_property(TEST ${_t} APPEND PROPERTY RESOURCE_LOCK ros_graph)
      break()
    endif()
  endforeach()
endforeach()
