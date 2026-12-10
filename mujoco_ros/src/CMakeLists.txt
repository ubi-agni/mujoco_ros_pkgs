# PNG codec; no current consumer since the test-only legacy viewer was removed.
add_library(lodepng OBJECT
  ../third_party/lodepng/lodepng.cpp
)
set_property(TARGET lodepng PROPERTY POSITION_INDEPENDENT_CODE ON)
target_include_directories(lodepng SYSTEM PRIVATE
  ${PROJECT_SOURCE_DIR}/third_party/lodepng
)
target_link_libraries(lodepng PRIVATE project_option)
add_library(mujoco_ros::lodepng ALIAS lodepng)

# Browser state payload codec vendored from mujoco-studio (see third_party/mujoco_studio_web/README.md).
add_library(mujoco_ros_web_payload OBJECT
  ../third_party/mujoco_studio_web/state_payload.cc
)
set_property(TARGET mujoco_ros_web_payload PROPERTY POSITION_INDEPENDENT_CODE ON)
target_include_directories(mujoco_ros_web_payload PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/third_party/mujoco_studio_web>
)
target_link_libraries(mujoco_ros_web_payload PUBLIC mujoco::mujoco)

# Compiled model bundles served to the browser client (no ROS or Studio dependency).
add_library(mujoco_ros_web_model_store OBJECT
  studio/web/model_store.cpp
)
set_property(TARGET mujoco_ros_web_model_store PROPERTY POSITION_INDEPENDENT_CODE ON)
target_include_directories(mujoco_ros_web_model_store PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
)
target_link_libraries(mujoco_ros_web_model_store PUBLIC ZLIB::ZLIB PRIVATE project_option project_warning)

# Browser sessions of the web viewer: roster, /state flow control, UI slot and ViewerRegistry hooks.
add_library(mujoco_ros_web_session OBJECT
  studio/web/session_table.cpp
)
set_property(TARGET mujoco_ros_web_session PROPERTY POSITION_INDEPENDENT_CODE ON)
target_include_directories(mujoco_ros_web_session PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
)
target_link_libraries(mujoco_ros_web_session PRIVATE project_option project_warning)

# Simulation Middleware Core: internal library (object files folded into mujoco_ros).
add_library(mujoco_ros_middleware OBJECT
  middleware/middleware_core.cpp
  middleware/model_edit_batch.cpp
  middleware/plugin_host.cpp
  middleware/sim_time_policy.cpp
)
set_property(TARGET mujoco_ros_middleware PROPERTY POSITION_INDEPENDENT_CODE ON)
target_include_directories(mujoco_ros_middleware PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(mujoco_ros_middleware PUBLIC mujoco::mujoco)
target_link_libraries(mujoco_ros_middleware PRIVATE project_option project_warning)

if(ROS_VERSION EQUAL "1")
  set(MJR_SOURCE_FILES
    ros_one/plugin_utils.cpp
    ros_one/server_context.cpp
    ros_one/camera_stream_sink.cpp
    ros_one/description_source_resolve.cpp
    runtime_options.cpp
    sensor_hub.cpp
    server_context.cpp
    plugin_control_api.cpp
    offscreen_camera_publisher.cpp
    extended_params.cpp
    description_text_inject.cpp
    description_converter.cpp
    description_bundle.cpp
    mesh_uri_prep.cpp
    glb_visual_prep.cpp
    ascii_stl_convert.cpp
  )
else()
  set(MJR_SOURCE_FILES
    ros_two/plugin_utils.cpp
    ros_two/server_context.cpp
    ros_two/camera_stream_sink.cpp
    ros_two/description_source_resolve.cpp
    runtime_options.cpp
    sensor_hub.cpp
    server_context.cpp
    plugin_control_api.cpp
    offscreen_camera_publisher.cpp
    extended_params.cpp
    description_text_inject.cpp
    description_converter.cpp
    description_bundle.cpp
    mesh_uri_prep.cpp
    glb_visual_prep.cpp
    ascii_stl_convert.cpp
  )
endif()

add_library(${PROJECT_NAME} SHARED
  $<TARGET_OBJECTS:mujoco_ros_middleware>
  ${MJR_SOURCE_FILES}
)
if(BUILD_TESTING OR CATKIN_ENABLE_TESTING)
  target_compile_definitions(${PROJECT_NAME} PUBLIC MJR_BUILD_TESTING=1)
endif()

target_include_directories(${PROJECT_NAME}
  PUBLIC
    ${mujoco_include_DIRS}
    $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
    $<BUILD_INTERFACE:${GENERATED_HEADERS_DIR}>
    $<INSTALL_INTERFACE:include>
)

target_include_directories(${PROJECT_NAME} SYSTEM PUBLIC
  ${catkin_INCLUDE_DIRS}
)

target_include_directories(${PROJECT_NAME} SYSTEM PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/../third_party/cgltf
)
target_link_libraries(${PROJECT_NAME}
  PUBLIC
   mujoco::mujoco
   mujoco_ros_render_core
  PRIVATE
   tinyxml2::tinyxml2
   project_option
   project_warning
)
# Public headers expose FrameLease / RenderCore. Dependents must inherit the
# render_core link (ROS 1 SHARED + ld --as-needed does not follow PRIVATE).
get_target_property(_mjr_public_libs ${PROJECT_NAME} INTERFACE_LINK_LIBRARIES)
if(NOT _mjr_public_libs MATCHES "mujoco_ros_render_core")
  message(FATAL_ERROR
    "mujoco_ros must PUBLIC-link mujoco_ros_render_core (INTERFACE_LINK_LIBRARIES=${_mjr_public_libs})")
endif()
if (ROS_VERSION EQUAL "1")
  target_link_libraries(${PROJECT_NAME}
    PUBLIC
      ${catkin_LIBRARIES}
    PRIVATE
      catkin_pkg
  )

else()
  ament_target_dependencies(${PROJECT_NAME}
    PUBLIC
      ament_index_cpp
      rclcpp
      rclcpp_lifecycle
      rclcpp_action
      pluginlib
      tf2
      tf2_ros
      image_transport
      camera_info_manager
      mujoco_ros_msgs
      rosgraph_msgs
      lifecycle_msgs
      geometry_msgs
      tf2_geometry_msgs
      sensor_msgs
      std_srvs
      std_msgs
  )
endif()

# Attaches the Middleware Core to a Studio-owned simulation.
add_library(mujoco_ros_studio_adapter OBJECT
  studio/attach_detach_service.cpp
  studio/studio_adapter.cpp
  studio/studio_control_backend.cpp
  studio/initial_load.cpp
  studio/description_prepare.cpp
  studio/dropped_model.cpp
  studio/studio_server.cpp
  studio/viewer_registry.cpp
  studio/web/asset_probe.cpp
  studio/web/drop_store.cpp
  studio/web/web_frame.cpp
  studio/web/web_viewer_listener.cpp
)
set_property(TARGET mujoco_ros_studio_adapter PROPERTY POSITION_INDEPENDENT_CODE ON)
# Object libraries do not carry their link dependencies to the targets that fold in their objects, so ZLIB and
# Threads are public.
target_link_libraries(mujoco_ros_studio_adapter
  PUBLIC
    mujoco_ros_middleware
    mujoco_ros_render_core
    mujoco::studio
    ZLIB::ZLIB
    Threads::Threads
  PRIVATE
    mujoco_ros_web_payload
    mujoco_ros_web_model_store
    mujoco_ros_web_session
    Boost::headers
    project_option
    project_warning
)
# studio/web/web_ui_port.h uses C++20 std::span.
target_compile_features(mujoco_ros_studio_adapter PRIVATE cxx_std_20)

# Objects of one object library never reach the targets that fold in another, so every consumer of the adapter takes
# this list.
set(MJR_STUDIO_ADAPTER_OBJECTS
  $<TARGET_OBJECTS:mujoco_ros_studio_adapter>
  $<TARGET_OBJECTS:mujoco_ros_web_payload>
  $<TARGET_OBJECTS:mujoco_ros_web_model_store>
  $<TARGET_OBJECTS:mujoco_ros_web_session>
)
set(MJR_STUDIO_ADAPTER_OBJECTS "${MJR_STUDIO_ADAPTER_OBJECTS}" PARENT_SCOPE)

# Installed so middleware-free and flavor executables compose the Core with Studio without recompiling the adapter.
# Studio stays a private link: only the executable that calls LaunchStudio needs it.
add_library(mujoco_ros_studio SHARED
  ${MJR_STUDIO_ADAPTER_OBJECTS}
  studio/ros_api_service.cpp
  studio/ros_studio_server.cpp
)
target_link_libraries(mujoco_ros_studio
  PUBLIC ${PROJECT_NAME}
  PRIVATE mujoco::studio ZLIB::ZLIB Threads::Threads project_option project_warning
)

# The ROS Simulation Server runs on the Studio host only.
add_executable(mujoco_server mujoco_server_main.cpp)
target_link_libraries(mujoco_server
  PRIVATE
    mujoco_ros_studio
    project_option
    project_warning
)
