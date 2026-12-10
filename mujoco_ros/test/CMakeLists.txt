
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

# Plain (no ROS node, no launch file) gtest unit tests for the Robot
# Description Converter module -- unlike add_mujoco_ros_integration_test
# below, these compile the needed sources directly and never spin up a live node.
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
      ${PROJECT_SOURCE_DIR}/include
      ${PROJECT_SOURCE_DIR}/test_env/include
      ${GENERATED_HEADERS_DIR}
      ${mujoco_include_DIRS}
    )
    set(MJR_UNIT_LINK_MAIN TRUE)
    if(TEST_NAME STREQUAL "description_converter_test")
      set(MJR_UNIT_LINK_MAIN FALSE)
      target_sources(${TEST_NAME} PRIVATE
        ../src/extended_params.cpp
        ../src/description_converter.cpp
        ../src/mesh_uri_prep.cpp
        ../src/glb_visual_prep.cpp
        ../src/ascii_stl_convert.cpp
      )
      target_include_directories(${TEST_NAME} SYSTEM PRIVATE
        ${PROJECT_SOURCE_DIR}/third_party/cgltf
      )
      if(ROS_VERSION EQUAL 1)
        target_link_libraries(${TEST_NAME}
          ${MJR_ROS1_ROSLIB_LIBRARY}
          ${MJR_ROS1_ROSCONSOLE_LIBRARY}
        )
      elseif(ROS_VERSION EQUAL 2 AND CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(${TEST_NAME} PRIVATE -Wno-error=old-style-cast)
      endif()
    elseif(TEST_NAME STREQUAL "description_bundle_test")
      set(MJR_UNIT_LINK_MAIN FALSE)
      target_sources(${TEST_NAME} PRIVATE ../src/description_bundle.cpp)
    elseif(TEST_NAME STREQUAL "description_text_inject_test")
      set(MJR_UNIT_LINK_MAIN FALSE)
      target_sources(${TEST_NAME} PRIVATE ../src/description_text_inject.cpp)
    elseif(TEST_NAME STREQUAL "mesh_uri_prep_test")
      # Keep mesh URI coverage master-free. Linking the full mujoco_ros shared
      # library pulls in runtime ROS publishers that wait for a master during
      # static initialization; this unit only needs the mesh-prep sources.
      set(MJR_UNIT_LINK_MAIN FALSE)
      target_sources(${TEST_NAME} PRIVATE
        ../src/mesh_uri_prep.cpp
        ../src/glb_visual_prep.cpp
        ../src/ascii_stl_convert.cpp
      )
      target_include_directories(${TEST_NAME} SYSTEM PRIVATE
        ${PROJECT_SOURCE_DIR}/third_party/cgltf
      )
    elseif(TEST_NAME STREQUAL "glb_visual_prep_test")
      set(MJR_UNIT_LINK_MAIN FALSE)
      target_sources(${TEST_NAME} PRIVATE ../src/glb_visual_prep.cpp)
      target_include_directories(${TEST_NAME} SYSTEM PRIVATE
        ${PROJECT_SOURCE_DIR}/third_party/cgltf
      )
      if(ROS_VERSION EQUAL 2 AND CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(${TEST_NAME} PRIVATE -Wno-error=old-style-cast)
      endif()
    elseif(TEST_NAME STREQUAL "ascii_stl_convert_test")
      set(MJR_UNIT_LINK_MAIN FALSE)
      target_sources(${TEST_NAME} PRIVATE
        ../src/mesh_uri_prep.cpp
        ../src/glb_visual_prep.cpp
        ../src/ascii_stl_convert.cpp
      )
      target_include_directories(${TEST_NAME} SYSTEM PRIVATE
        ${PROJECT_SOURCE_DIR}/third_party/cgltf
      )
    elseif(TEST_NAME STREQUAL "viewer_geom_defaults_test")
      set(MJR_UNIT_LINK_MAIN FALSE)
    elseif(TEST_NAME STREQUAL "runtime_options_test")
      set(MJR_UNIT_LINK_MAIN FALSE)
      target_sources(${TEST_NAME} PRIVATE ../src/runtime_options.cpp)
    elseif(TEST_NAME STREQUAL "middleware_core_test" OR TEST_NAME STREQUAL "model_edit_batch_test" OR TEST_NAME STREQUAL "sim_time_policy_test")
      set(MJR_UNIT_LINK_MAIN FALSE)
      target_sources(${TEST_NAME} PRIVATE $<TARGET_OBJECTS:mujoco_ros_middleware> ../src/runtime_options.cpp)
    elseif(TEST_NAME STREQUAL "attach_detach_service_test")
      set(MJR_UNIT_LINK_MAIN FALSE)
      target_sources(${TEST_NAME} PRIVATE
        $<TARGET_OBJECTS:mujoco_ros_middleware>
        ../src/runtime_options.cpp
        ../src/studio/attach_detach_service.cpp
      )
    elseif(TEST_NAME STREQUAL "ros_api_service_test")
      set(MJR_UNIT_LINK_MAIN FALSE)
      target_sources(${TEST_NAME} PRIVATE
        $<TARGET_OBJECTS:mujoco_ros_middleware>
        ../src/runtime_options.cpp
        ../src/plugin_control_api.cpp
        ../src/studio/ros_api_service.cpp
      )
    elseif(TEST_NAME STREQUAL "viewer_registry_test")
      set(MJR_UNIT_LINK_MAIN FALSE)
      target_sources(${TEST_NAME} PRIVATE ../src/studio/viewer_registry.cpp)
    elseif(TEST_NAME STREQUAL "web_payload_test")
      set(MJR_UNIT_LINK_MAIN FALSE)
      target_link_libraries(${TEST_NAME} mujoco_ros_web_payload)
    elseif(TEST_NAME STREQUAL "web_model_store_test")
      set(MJR_UNIT_LINK_MAIN FALSE)
      target_sources(${TEST_NAME} PRIVATE $<TARGET_OBJECTS:mujoco_ros_web_model_store>)
      target_link_libraries(${TEST_NAME} ZLIB::ZLIB)
    elseif(TEST_NAME STREQUAL "web_session_test")
      set(MJR_UNIT_LINK_MAIN FALSE)
      target_sources(${TEST_NAME} PRIVATE $<TARGET_OBJECTS:mujoco_ros_web_session> ../src/studio/viewer_registry.cpp)
    elseif(TEST_NAME STREQUAL "web_asset_probe_test")
      set(MJR_UNIT_LINK_MAIN FALSE)
      target_sources(${TEST_NAME} PRIVATE ../src/studio/web/asset_probe.cpp)
    elseif(TEST_NAME STREQUAL "server_context_test")
      set(MJR_UNIT_LINK_MAIN FALSE)
      target_sources(${TEST_NAME} PRIVATE
        $<TARGET_OBJECTS:mujoco_ros_middleware>
        ../src/runtime_options.cpp
        ../src/sensor_hub.cpp
        ../src/server_context.cpp
        ../src/plugin_control_api.cpp
        ../src/offscreen_camera_publisher.cpp
      )
      target_link_libraries(${TEST_NAME} mujoco_ros_render_core)
    elseif(TEST_NAME STREQUAL "plugin_host_test")
      set(MJR_UNIT_LINK_MAIN FALSE)
      target_sources(${TEST_NAME} PRIVATE ../src/middleware/plugin_host.cpp)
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
      target_link_libraries(${TEST_NAME} mujoco_ros_render_core)
    else()
      target_link_libraries(${TEST_NAME} mujoco_ros)
    endif()
    target_link_libraries(${TEST_NAME}
      mujoco::mujoco
      tinyxml2::tinyxml2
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
    if(ROS_VERSION EQUAL 2 AND CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang" AND
       (TEST_NAME STREQUAL "mesh_uri_prep_test" OR
        TEST_NAME STREQUAL "glb_visual_prep_test" OR
        TEST_NAME STREQUAL "ascii_stl_convert_test"))
      target_compile_options(${TEST_NAME} PRIVATE -Wno-error=old-style-cast)
    endif()
  endif()
endfunction()

if(ROS_VERSION EQUAL 1)
  catkin_add_gtest(extended_params_test
    description/extended_params_test.cpp
    ../src/extended_params.cpp
  )
elseif(ROS_VERSION EQUAL 2)
  ament_add_gtest(extended_params_test
    description/extended_params_test.cpp
    ../src/extended_params.cpp
  )
endif()
if(TARGET extended_params_test)
  target_include_directories(extended_params_test BEFORE PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../../mujoco_ros_testing_utils/include
    ${PROJECT_SOURCE_DIR}/include
  )
  if(ROS_VERSION EQUAL 1)
    target_include_directories(extended_params_test SYSTEM PRIVATE ${catkin_INCLUDE_DIRS})
  elseif(ROS_VERSION EQUAL 2)
    target_include_directories(extended_params_test PRIVATE ${CMAKE_BINARY_DIR}/include)
  endif()
  target_compile_definitions(extended_params_test PRIVATE
    TEST_RESOURCES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/resources"
  )
  if(ROS_VERSION EQUAL 1)
    target_link_libraries(extended_params_test gtest_main)
  endif()
  target_link_libraries(extended_params_test
    tinyxml2::tinyxml2
    project_option
    project_warning
  )
  if(ROS_VERSION EQUAL 1)
    target_link_libraries(extended_params_test ${MJR_ROS1_ROSCONSOLE_LIBRARY})
  elseif(ROS_VERSION EQUAL 2)
    ament_target_dependencies(extended_params_test rclcpp)
  endif()
endif()
add_mujoco_ros_unit_test(description_converter_test SOURCES description/description_converter_test.cpp)
add_mujoco_ros_unit_test(description_text_inject_test SOURCES description_text_inject_test.cpp)
add_mujoco_ros_unit_test(description_bundle_test SOURCES description/description_bundle_test.cpp)
add_mujoco_ros_unit_test(mesh_uri_prep_test SOURCES description/mesh_uri_prep_test.cpp)
add_mujoco_ros_unit_test(glb_visual_prep_test SOURCES description/glb_visual_prep_test.cpp)
add_mujoco_ros_unit_test(ascii_stl_convert_test SOURCES description/ascii_stl_convert_test.cpp)
add_mujoco_ros_unit_test(viewer_geom_defaults_test SOURCES render/viewer_geom_defaults_test.cpp)
add_mujoco_ros_unit_test(runtime_options_test SOURCES plugin_host/runtime_options_test.cpp)
add_mujoco_ros_unit_test(plugin_host_test SOURCES plugin_host/plugin_host_test.cpp)
add_mujoco_ros_unit_test(middleware_core_test SOURCES plugin_host/middleware_core_test.cpp)
add_mujoco_ros_unit_test(model_edit_batch_test SOURCES plugin_host/model_edit_batch_test.cpp)
add_mujoco_ros_unit_test(sim_time_policy_test SOURCES plugin_host/sim_time_policy_test.cpp)
add_mujoco_ros_unit_test(attach_detach_service_test SOURCES studio/attach_detach_service_test.cpp)
add_mujoco_ros_unit_test(ros_api_service_test SOURCES studio/ros_api_service_test.cpp)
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
  # by rostest, matching the mujoco_env_test convention.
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
    tinyxml2::tinyxml2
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
    ${CMAKE_CURRENT_SOURCE_DIR}/render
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
    endif()
    target_link_libraries(${TEST_NAME}
      mujoco_ros_render_core
      project_option
      project_warning
    )
  endif()
endfunction()

add_render_core_unit_test(render_demand_test render/render_demand_test.cpp)
add_render_core_unit_test(frame_boundary_test render/frame_boundary_test.cpp)
add_render_core_unit_test(render_core_test render/render_core_test.cpp)
add_render_core_unit_test(offscreen_host_test render/offscreen_host_test.cpp)
if(TARGET render_core_test)
  target_include_directories(render_core_test PRIVATE ${PROJECT_SOURCE_DIR}/src ${GENERATED_HEADERS_DIR})
endif()

add_test(NAME render_backend_config_contract
  COMMAND ${CMAKE_COMMAND}
    -P ${PROJECT_SOURCE_DIR}/cmake/render_backend_config_test.cmake
)
set_tests_properties(render_backend_config_contract PROPERTIES TIMEOUT 30)

set(MJR_PRODUCTION_BINARIES $<TARGET_FILE:${PROJECT_NAME}> $<TARGET_FILE:mujoco_ros_render_core>)
list(APPEND MJR_PRODUCTION_BINARIES $<TARGET_FILE:mujoco_ros_studio> $<TARGET_FILE:mujoco_server>)
if(TARGET pymujoco_ros)
  list(APPEND MJR_PRODUCTION_BINARIES $<TARGET_FILE:pymujoco_ros>)
endif()
add_test(NAME production_has_no_mujoco_env_owner
  COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/studio/production_owner_audit.sh
    ${PROJECT_SOURCE_DIR}/include/mujoco_ros ${PROJECT_SOURCE_DIR}/test_env/include/mujoco_ros
    ${MJR_PRODUCTION_BINARIES}
)
set_tests_properties(production_has_no_mujoco_env_owner PROPERTIES TIMEOUT 30)
add_test(NAME production_owner_audit_detects_owners
  COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/studio/production_owner_audit_selftest.sh
    ${CMAKE_CURRENT_SOURCE_DIR}/studio/production_owner_audit.sh ${PROJECT_SOURCE_DIR}/test_env/include/mujoco_ros
    $<TARGET_FILE:mujoco_ros_test_env>
)
set_tests_properties(production_owner_audit_detects_owners PROPERTIES TIMEOUT 30)

# Studio needs an X display even in opengl_headless mode. Studio persists its
# settings in $HOME/.mujoco.ini, so tests point HOME into the build tree.
set(MJR_STUDIO_TEST_HOME "${CMAKE_CURRENT_BINARY_DIR}/studio_home")
file(MAKE_DIRECTORY "${MJR_STUDIO_TEST_HOME}")

# launch_server brings up the Studio-hosted mujoco_server; /clock must follow Studio stepping.
if(ROS_VERSION EQUAL 1)
  foreach(UNPAUSE true false)
    add_rostest(launch/mujoco_server.test
      ARGS unpause:=${UNPAUSE} studio_home:=${MJR_STUDIO_TEST_HOME}
      DEPENDENCIES mujoco_server
    )
  endforeach()
  foreach(STUDIO_CHECK camera plugins)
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
  add_launch_test(launch/mujoco_server_camera.test.py
    TARGET mujoco_server_camera_launch_test
    ARGS "studio_home:=${MJR_STUDIO_TEST_HOME}"
      "modelfile:=${CMAKE_CURRENT_SOURCE_DIR}/resources/studio_offscreen_world.xml"
    TIMEOUT 120
  )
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
set(MJR_REJECT_CASES wait_for_xml num_steps missing_model sim_time_rewind_not_bool topic_urdf_never_published)
set(MJR_REJECT_wait_for_xml "wait_for_xml is not supported" "wait_for_xml:=true")
set(MJR_REJECT_num_steps "num_steps is not supported" "num_steps:=1")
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
  target_sources(studio_adapter_test PRIVATE
    $<TARGET_OBJECTS:mujoco_ros_middleware>
    ${MJR_STUDIO_ADAPTER_OBJECTS}
    ../src/runtime_options.cpp
  )
  target_compile_definitions(studio_adapter_test PRIVATE
    TEST_MODEL_FILE="${PROJECT_SOURCE_DIR}/assets/pendulum_world.xml"
    TEST_STUDIO_HOME="${MJR_STUDIO_TEST_HOME}"
    TEST_STUDIO_APP_SOURCE="${PROJECT_SOURCE_DIR}/../mujoco_studio/library/studio/app.cc"
    TEST_STUDIO_LAUNCHER_SOURCE="${PROJECT_SOURCE_DIR}/../mujoco_studio/library/studio/launcher.cc"
  )
  target_link_libraries(studio_adapter_test mujoco_ros_studio_adapter project_option)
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
  target_sources(studio_spec_editor_recompile_test PRIVATE
    $<TARGET_OBJECTS:mujoco_ros_middleware>
    ${MJR_STUDIO_ADAPTER_OBJECTS}
    ../src/runtime_options.cpp
  )
  target_compile_definitions(studio_spec_editor_recompile_test PRIVATE
    TEST_STUDIO_HOME="${MJR_STUDIO_TEST_HOME}"
  )
  target_include_directories(studio_spec_editor_recompile_test PRIVATE
    ${MUJOCO_DIR}/include
    ${MUJOCO_DIR}/include/SDL2
  )
  target_link_libraries(studio_spec_editor_recompile_test mujoco_ros_studio_adapter mujoco::studio project_option)
  target_compile_features(studio_spec_editor_recompile_test PRIVATE cxx_std_20)
endif()

if(ROS_VERSION EQUAL 1)
  catkin_add_gtest(studio_attach_detach_test studio/studio_attach_detach_test.cpp TIMEOUT 120)
  target_link_libraries(studio_attach_detach_test gtest_main)
elseif(ROS_VERSION EQUAL 2)
  ament_add_gtest(studio_attach_detach_test studio/studio_attach_detach_test.cpp TIMEOUT 120)
endif()
if(TARGET studio_attach_detach_test)
  target_sources(studio_attach_detach_test PRIVATE
    $<TARGET_OBJECTS:mujoco_ros_middleware>
    ${MJR_STUDIO_ADAPTER_OBJECTS}
    ../src/runtime_options.cpp
  )
  target_compile_definitions(studio_attach_detach_test PRIVATE
    TEST_STUDIO_HOME="${MJR_STUDIO_TEST_HOME}"
    TEST_RESOURCES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/resources"
  )
  target_include_directories(studio_attach_detach_test PRIVATE
    ${MUJOCO_DIR}/include
    ${MUJOCO_DIR}/include/SDL2
  )
  target_link_libraries(studio_attach_detach_test mujoco_ros_studio_adapter mujoco::studio project_option)
  target_compile_features(studio_attach_detach_test PRIVATE cxx_std_20)
endif()

if(ROS_VERSION EQUAL 1)
  catkin_add_gtest(studio_ros_api_test studio/studio_ros_api_test.cpp TIMEOUT 180)
  target_link_libraries(studio_ros_api_test gtest_main)
elseif(ROS_VERSION EQUAL 2)
  ament_add_gtest(studio_ros_api_test studio/studio_ros_api_test.cpp TIMEOUT 180)
endif()
if(TARGET studio_ros_api_test)
  target_sources(studio_ros_api_test PRIVATE
    $<TARGET_OBJECTS:mujoco_ros_middleware>
    ${MJR_STUDIO_ADAPTER_OBJECTS}
    ../src/runtime_options.cpp
    ../src/studio/ros_api_service.cpp
  )
  target_compile_definitions(studio_ros_api_test PRIVATE
    TEST_STUDIO_HOME="${MJR_STUDIO_TEST_HOME}"
  )
  target_include_directories(studio_ros_api_test PRIVATE
    ${PROJECT_SOURCE_DIR}/include
    ${GENERATED_HEADERS_DIR}
    ${MUJOCO_DIR}/include
    ${MUJOCO_DIR}/include/SDL2
  )
  target_link_libraries(studio_ros_api_test ${PROJECT_NAME} mujoco_ros_studio_adapter mujoco::studio project_option)
  target_compile_features(studio_ros_api_test PRIVATE cxx_std_20)
endif()

if(ROS_VERSION EQUAL 1)
  catkin_add_gtest(studio_reload_world_test studio/studio_reload_world_test.cpp TIMEOUT 120)
  target_link_libraries(studio_reload_world_test gtest_main)
elseif(ROS_VERSION EQUAL 2)
  ament_add_gtest(studio_reload_world_test studio/studio_reload_world_test.cpp TIMEOUT 120)
endif()
if(TARGET studio_reload_world_test)
  target_sources(studio_reload_world_test PRIVATE
    $<TARGET_OBJECTS:mujoco_ros_middleware>
    ${MJR_STUDIO_ADAPTER_OBJECTS}
    ../src/runtime_options.cpp
  )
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
  target_link_libraries(studio_reload_world_test ${PROJECT_NAME} mujoco_ros_studio_adapter mujoco::studio project_option)
  target_compile_features(studio_reload_world_test PRIVATE cxx_std_20)
endif()

if(ROS_VERSION EQUAL 1)
  catkin_add_gtest(studio_string_load_test studio/studio_string_load_test.cpp TIMEOUT 120)
  target_link_libraries(studio_string_load_test gtest_main)
elseif(ROS_VERSION EQUAL 2)
  ament_add_gtest(studio_string_load_test studio/studio_string_load_test.cpp TIMEOUT 120)
endif()
if(TARGET studio_string_load_test)
  target_sources(studio_string_load_test PRIVATE
    $<TARGET_OBJECTS:mujoco_ros_middleware>
    ${MJR_STUDIO_ADAPTER_OBJECTS}
    ../src/runtime_options.cpp
  )
  target_compile_definitions(studio_string_load_test PRIVATE
    TEST_STUDIO_HOME="${MJR_STUDIO_TEST_HOME}"
  )
  target_include_directories(studio_string_load_test PRIVATE
    ${PROJECT_SOURCE_DIR}/include
    ${GENERATED_HEADERS_DIR}
    ${MUJOCO_DIR}/include
    ${MUJOCO_DIR}/include/SDL2
  )
  target_link_libraries(studio_string_load_test ${PROJECT_NAME} mujoco_ros_studio_adapter mujoco::studio project_option)
  target_compile_features(studio_string_load_test PRIVATE cxx_std_20)
endif()

if(ROS_VERSION EQUAL 1)
  catkin_add_gtest(studio_body_geom_edit_test studio/studio_body_geom_edit_test.cpp TIMEOUT 120)
  target_link_libraries(studio_body_geom_edit_test gtest_main)
elseif(ROS_VERSION EQUAL 2)
  ament_add_gtest(studio_body_geom_edit_test studio/studio_body_geom_edit_test.cpp TIMEOUT 120)
endif()
if(TARGET studio_body_geom_edit_test)
  target_sources(studio_body_geom_edit_test PRIVATE
    $<TARGET_OBJECTS:mujoco_ros_middleware>
    ${MJR_STUDIO_ADAPTER_OBJECTS}
    ../src/runtime_options.cpp
  )
  target_compile_definitions(studio_body_geom_edit_test PRIVATE
    TEST_STUDIO_HOME="${MJR_STUDIO_TEST_HOME}"
  )
  target_include_directories(studio_body_geom_edit_test PRIVATE
    ${PROJECT_SOURCE_DIR}/include
    ${GENERATED_HEADERS_DIR}
    ${MUJOCO_DIR}/include
    ${MUJOCO_DIR}/include/SDL2
  )
  target_link_libraries(studio_body_geom_edit_test ${PROJECT_NAME} mujoco_ros_studio_adapter mujoco::studio project_option)
  target_compile_features(studio_body_geom_edit_test PRIVATE cxx_std_20)
endif()

if(ROS_VERSION EQUAL 1)
  catkin_add_gtest(studio_eq_constraint_test studio/studio_eq_constraint_test.cpp TIMEOUT 120)
  target_link_libraries(studio_eq_constraint_test gtest_main)
elseif(ROS_VERSION EQUAL 2)
  ament_add_gtest(studio_eq_constraint_test studio/studio_eq_constraint_test.cpp TIMEOUT 120)
endif()
if(TARGET studio_eq_constraint_test)
  target_sources(studio_eq_constraint_test PRIVATE
    $<TARGET_OBJECTS:mujoco_ros_middleware>
    ${MJR_STUDIO_ADAPTER_OBJECTS}
    ../src/runtime_options.cpp
  )
  target_compile_definitions(studio_eq_constraint_test PRIVATE
    TEST_STUDIO_HOME="${MJR_STUDIO_TEST_HOME}"
  )
  target_include_directories(studio_eq_constraint_test PRIVATE
    ${PROJECT_SOURCE_DIR}/include
    ${GENERATED_HEADERS_DIR}
    ${MUJOCO_DIR}/include
    ${MUJOCO_DIR}/include/SDL2
  )
  target_link_libraries(studio_eq_constraint_test ${PROJECT_NAME} mujoco_ros_studio_adapter mujoco::studio project_option)
  target_compile_features(studio_eq_constraint_test PRIVATE cxx_std_20)
endif()

if(ROS_VERSION EQUAL 1)
  catkin_add_gtest(studio_initial_joint_states_test studio/studio_initial_joint_states_test.cpp TIMEOUT 120)
  target_link_libraries(studio_initial_joint_states_test gtest_main)
elseif(ROS_VERSION EQUAL 2)
  ament_add_gtest(studio_initial_joint_states_test studio/studio_initial_joint_states_test.cpp TIMEOUT 120)
endif()
if(TARGET studio_initial_joint_states_test)
  target_sources(studio_initial_joint_states_test PRIVATE
    $<TARGET_OBJECTS:mujoco_ros_middleware>
    ${MJR_STUDIO_ADAPTER_OBJECTS}
    ../src/runtime_options.cpp
  )
  target_compile_definitions(studio_initial_joint_states_test PRIVATE
    TEST_STUDIO_HOME="${MJR_STUDIO_TEST_HOME}"
  )
  target_include_directories(studio_initial_joint_states_test PRIVATE
    ${PROJECT_SOURCE_DIR}/include
    ${GENERATED_HEADERS_DIR}
    ${MUJOCO_DIR}/include
    ${MUJOCO_DIR}/include/SDL2
  )
  target_link_libraries(studio_initial_joint_states_test ${PROJECT_NAME} mujoco_ros_studio_adapter mujoco::studio project_option)
  target_compile_features(studio_initial_joint_states_test PRIVATE cxx_std_20)
endif()

if(ROS_VERSION EQUAL 1)
  catkin_add_gtest(studio_lazy_spec_test studio/studio_lazy_spec_test.cpp TIMEOUT 120)
  target_link_libraries(studio_lazy_spec_test gtest_main)
elseif(ROS_VERSION EQUAL 2)
  ament_add_gtest(studio_lazy_spec_test studio/studio_lazy_spec_test.cpp TIMEOUT 120)
endif()
if(TARGET studio_lazy_spec_test)
  target_sources(studio_lazy_spec_test PRIVATE
    $<TARGET_OBJECTS:mujoco_ros_middleware>
    ${MJR_STUDIO_ADAPTER_OBJECTS}
    ../src/runtime_options.cpp
  )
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
  target_link_libraries(studio_lazy_spec_test ${PROJECT_NAME} mujoco_ros_studio_adapter mujoco::studio project_option)
  target_compile_features(studio_lazy_spec_test PRIVATE cxx_std_20)
endif()

if(ROS_VERSION EQUAL 1)
  catkin_add_gtest(web_viewer_listener_test studio/web_viewer_listener_test.cpp TIMEOUT 120)
  target_link_libraries(web_viewer_listener_test gtest_main)
elseif(ROS_VERSION EQUAL 2)
  ament_add_gtest(web_viewer_listener_test studio/web_viewer_listener_test.cpp TIMEOUT 120)
endif()
if(TARGET web_viewer_listener_test)
  target_sources(web_viewer_listener_test PRIVATE
    $<TARGET_OBJECTS:mujoco_ros_middleware>
    ${MJR_STUDIO_ADAPTER_OBJECTS}
    ../src/runtime_options.cpp
  )
  target_link_libraries(web_viewer_listener_test mujoco_ros_studio_adapter Boost::headers project_option)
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
  target_sources(studio_offscreen_test PRIVATE
    $<TARGET_OBJECTS:mujoco_ros_middleware>
    ${MJR_STUDIO_ADAPTER_OBJECTS}
    ../src/runtime_options.cpp
  )
  target_compile_definitions(studio_offscreen_test PRIVATE
    TEST_MODEL_FILE="${CMAKE_CURRENT_SOURCE_DIR}/resources/studio_offscreen_world.xml"
    TEST_STUDIO_HOME="${MJR_STUDIO_TEST_HOME}"
  )
  target_link_libraries(studio_offscreen_test mujoco_ros_studio_adapter project_option)
endif()

if(ROS_VERSION EQUAL 1)
  catkin_add_gtest(web_frame_test studio/web_frame_test.cpp TIMEOUT 120)
  target_link_libraries(web_frame_test gtest_main)
elseif(ROS_VERSION EQUAL 2)
  ament_add_gtest(web_frame_test studio/web_frame_test.cpp TIMEOUT 120)
endif()
if(TARGET web_frame_test)
  target_sources(web_frame_test PRIVATE
    $<TARGET_OBJECTS:mujoco_ros_middleware>
    ${MJR_STUDIO_ADAPTER_OBJECTS}
    ../src/runtime_options.cpp
  )
  target_compile_definitions(web_frame_test PRIVATE
    TEST_MODEL_FILE="${PROJECT_SOURCE_DIR}/assets/pendulum_world.xml"
    TEST_STUDIO_HOME="${MJR_STUDIO_TEST_HOME}"
  )
  # imgui.h for ImGuiKey values only.
  target_include_directories(web_frame_test PRIVATE
    ${PROJECT_SOURCE_DIR}/third_party/mujoco_studio_web
    ${MUJOCO_DIR}/include
  )
  target_link_libraries(web_frame_test mujoco_ros_studio_adapter project_option)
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
    ${PROJECT_SOURCE_DIR}/third_party/mujoco_studio_web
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
  target_sources(initial_load_test PRIVATE ../src/studio/initial_load.cpp ../src/studio/description_prepare.cpp)
  target_include_directories(initial_load_test PRIVATE ${PROJECT_SOURCE_DIR}/include ${GENERATED_HEADERS_DIR})
  target_compile_definitions(initial_load_test PRIVATE
    TEST_RESOURCES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/resources"
  )
  target_link_libraries(initial_load_test ${PROJECT_NAME} project_option)
endif()

if(ROS_VERSION EQUAL 1)
  catkin_add_gtest(description_prepare_test studio/description_prepare_test.cpp TIMEOUT 60)
  target_link_libraries(description_prepare_test gtest_main)
elseif(ROS_VERSION EQUAL 2)
  ament_add_gtest(description_prepare_test studio/description_prepare_test.cpp TIMEOUT 60)
endif()
if(TARGET description_prepare_test)
  target_sources(description_prepare_test PRIVATE ../src/studio/initial_load.cpp ../src/studio/description_prepare.cpp)
  target_include_directories(description_prepare_test PRIVATE ${PROJECT_SOURCE_DIR}/include ${GENERATED_HEADERS_DIR})
  target_compile_definitions(description_prepare_test PRIVATE
    TEST_RESOURCES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/resources"
  )
  target_link_libraries(description_prepare_test ${PROJECT_NAME} project_option)
endif()

if(ROS_VERSION EQUAL 1)
  catkin_add_gtest(dropped_model_test studio/dropped_model_test.cpp TIMEOUT 60)
  target_link_libraries(dropped_model_test gtest_main)
elseif(ROS_VERSION EQUAL 2)
  ament_add_gtest(dropped_model_test studio/dropped_model_test.cpp TIMEOUT 60)
endif()
if(TARGET dropped_model_test)
  target_sources(dropped_model_test PRIVATE
    ../src/studio/dropped_model.cpp
    ../src/studio/initial_load.cpp
    ../src/studio/description_prepare.cpp
  )
  target_include_directories(dropped_model_test PRIVATE ${PROJECT_SOURCE_DIR}/include ${GENERATED_HEADERS_DIR})
  target_compile_definitions(dropped_model_test PRIVATE
    TEST_RESOURCES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/resources"
  )
  target_link_libraries(dropped_model_test ${PROJECT_NAME} project_option)
endif()

# Topic sources need a ROS 2 graph; the ROS 1 twin has no test here because rostest needs a master.
if(ROS_VERSION EQUAL 2)
  ament_add_gtest(description_source_resolve_test studio/description_source_resolve_test.cpp TIMEOUT 60)
  target_sources(description_source_resolve_test PRIVATE ../src/studio/description_prepare.cpp)
  target_include_directories(description_source_resolve_test PRIVATE ${PROJECT_SOURCE_DIR}/include ${GENERATED_HEADERS_DIR})
  target_compile_definitions(description_source_resolve_test PRIVATE
    TEST_RESOURCES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/resources"
  )
  target_link_libraries(description_source_resolve_test ${PROJECT_NAME} project_option)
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

add_test(NAME render_core_standalone_installed
  COMMAND ${CMAKE_COMMAND}
    -DBUILD_DIR=${CMAKE_BINARY_DIR}
    -DSTANDALONE_SOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR}/render/render_core_standalone
    -DSTANDALONE_BINARY_DIR=${CMAKE_CURRENT_BINARY_DIR}/render_core_standalone_build
    -DINSTALL_PREFIX=${CMAKE_INSTALL_PREFIX}
    -DEXPECTED_MUJOCO_DIR=${MUJOCO_DIR}
    -DSTANDALONE_COVERAGE=${_render_core_standalone_coverage}
    -P ${CMAKE_CURRENT_SOURCE_DIR}/render/render_core_standalone/run_installed_smoke.cmake
)
set_tests_properties(render_core_standalone_installed PROPERTIES RUN_SERIAL TRUE)

# Helper function handling ROS 1/2 specific setup
function(add_mujoco_ros_integration_test TEST_NAME TEST_SOURCE)
  set(options USE_GTEST_MAIN NO_TEST_ENV)
  set(oneValueArgs ROS1_LAUNCH ROS2_LAUNCH)
  set(multiValueArgs EXTRA_LIBS)
  cmake_parse_arguments(TEST "${options}" "${oneValueArgs}" "${multiValueArgs}" "${ARGN}")

  # NO_TEST_ENV: the test needs the product library only, not the test-only MujocoEnv owner.
  if(TEST_NO_TEST_ENV)
    set(TEST_ENV_LIB ${PROJECT_NAME})
  else()
    set(TEST_ENV_LIB mujoco_ros_test_env)
  endif()

  if(ROS_VERSION EQUAL 1)
    add_rostest_gtest(${TEST_NAME}
      ${TEST_ROS1_LAUNCH}
      ${TEST_SOURCE}
    )

    add_dependencies(${TEST_NAME}
      ${${PROJECT_NAME}_EXPORTED_TARGETS}
      ${catkin_EXPORTED_TARGETS}
    )

    if(TEST_USE_GTEST_MAIN)
      target_link_libraries(${TEST_NAME} gtest_main)
    endif()

    target_link_libraries(${TEST_NAME}
      ${TEST_ENV_LIB}
      ${mujoco_ros_testing_utils_LIBRARIES}
      project_option
      project_warning
      ${TEST_EXTRA_LIBS}
    )

    target_include_directories(${TEST_NAME}
      BEFORE
      PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/../../mujoco_ros_testing_utils/include
        ${mujoco_ros_testing_utils_INCLUDE_DIRS}
    )
    target_include_directories(${TEST_NAME} PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}
      ${CMAKE_CURRENT_SOURCE_DIR}/plugin_host
    )
    target_compile_options(${TEST_NAME} PRIVATE
      "-I${CMAKE_CURRENT_SOURCE_DIR}/../../mujoco_ros_testing_utils/include"
    )
  elseif(ROS_VERSION EQUAL 2)
    set(TEST_EXECUTABLE ${TEST_NAME})
    set(TEST_LAUNCH_NAME ${TEST_NAME}_launch)

    ament_add_gtest_executable(${TEST_EXECUTABLE}
      ${TEST_SOURCE}
    )

    target_link_libraries(${TEST_EXECUTABLE}
      ${TEST_ENV_LIB}
      project_option
      project_warning
      ${TEST_EXTRA_LIBS}
    )

    target_include_directories(${TEST_EXECUTABLE} BEFORE PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/../../mujoco_ros_testing_utils/include
    )
    target_include_directories(${TEST_EXECUTABLE} PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}
      ${CMAKE_CURRENT_SOURCE_DIR}/plugin_host
    )
    target_compile_options(${TEST_EXECUTABLE} BEFORE PRIVATE
      "-I${CMAKE_CURRENT_SOURCE_DIR}/../../mujoco_ros_testing_utils/include"
    )

    # Register ROS 2 test launch file
    add_launch_test(${TEST_ROS2_LAUNCH}
      TARGET ${TEST_LAUNCH_NAME}
      ARGS "test_binary:=$<TARGET_FILE:${TEST_EXECUTABLE}>"
    )
  endif()
endfunction()

add_mujoco_ros_integration_test(
  description_converter_integration_test
  description/description_converter_test.cpp
  USE_GTEST_MAIN
  NO_TEST_ENV
  ROS1_LAUNCH launch/description_converter_integration.test
  ROS2_LAUNCH launch/description_converter_integration.test.py
)
target_compile_definitions(description_converter_integration_test PRIVATE
  TEST_RESOURCES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/resources"
  DESCRIPTION_CONVERTER_INTEGRATION_TESTS
)
add_mujoco_ros_integration_test(
  mujoco_env_test
  env/mujoco_env_test.cpp
  ROS1_LAUNCH launch/mujoco_env.test
  ROS2_LAUNCH launch/mujoco_env.test.py
)
target_compile_definitions(mujoco_env_test PRIVATE TEST_RESOURCES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/resources")
if(ROS_VERSION EQUAL 1 AND WITH_GUI STREQUAL "ON")
  # Child-process lifetime coverage has separate rostest ownership so its
  # _exit()-based child status cannot obscure regular GUI environment results.
  add_rostest(launch/mujoco_env_lifetime.test)
endif()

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

add_mujoco_ros_integration_test(
  ros_interface_test
  env/ros_interface_test.cpp
  ROS1_LAUNCH launch/ros_interface.test
  ROS2_LAUNCH launch/ros_interface.test.py
)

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
  elseif(ROS_VERSION EQUAL 2)
    foreach(PY_TEST ${MJR_PYTHON_TESTS})
      add_launch_test(launch/${PY_TEST}.test.py
        TARGET ${PY_TEST}_test
        ARGS
          "test_script:=${CMAKE_CURRENT_SOURCE_DIR}/python/${PY_TEST}_test.py"
          "python_module_path:=$<TARGET_FILE_DIR:pymujoco_ros>"
          "python_package_path:=${PROJECT_SOURCE_DIR}/python/src"
          "studio_home:=${MJR_STUDIO_TEST_HOME}"
        TIMEOUT 120
      )
      if(TARGET ${PY_TEST}_test)
        add_dependencies(${PY_TEST}_test pymujoco_ros mujoco_testplugin)
      endif()
    endforeach()
  endif()
endif()
