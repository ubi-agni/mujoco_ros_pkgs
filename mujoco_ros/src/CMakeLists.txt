# Viewer
add_library(lodepng OBJECT
  ../third_party/lodepng/lodepng.cpp
)
set_property(TARGET lodepng PROPERTY POSITION_INDEPENDENT_CODE ON)
target_include_directories(lodepng SYSTEM PRIVATE
  ${PROJECT_SOURCE_DIR}/third_party/lodepng
)
target_link_libraries(lodepng PRIVATE project_option)
add_library(mujoco_ros::lodepng ALIAS lodepng)

if(WITH_GUI STREQUAL "ON")
  add_library(platform_ui_adapter OBJECT
    $<TARGET_OBJECTS:lodepng>
    glfw_adapter.cc
    platform_ui_adapter.cc
  )
  set_property(TARGET platform_ui_adapter PROPERTY POSITION_INDEPENDENT_CODE ON)
  target_include_directories(platform_ui_adapter PUBLIC
    $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
    ${GLFW_INTERFACE_INCLUDE_DIRECTORIES}
  )
  target_link_libraries(platform_ui_adapter
    PUBLIC
      mujoco::mujoco
      ${GLFW}
    PRIVATE
      mujoco_ros::lodepng
      project_option
      project_warning
  )
  add_library(mujoco_ros::platform_ui_adapter ALIAS platform_ui_adapter)
endif()

# Simulation Middleware Core: internal library (object files folded into mujoco_ros).
add_library(mujoco_ros_middleware OBJECT
  middleware/middleware_core.cpp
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
    mujoco_env.cpp
    ros_one/ros_api.cpp
    ros_one/parameter_interface.cpp
    ros_one/plugin_utils.cpp
    ros_one/server_context.cpp
    ros_one/camera_stream_sink.cpp
    physics.cpp
    runtime_options.cpp
    sensor_hub.cpp
    server_context.cpp
    plugin_control_api.cpp
    offscreen_camera_publisher.cpp
    interface.cpp
    loading.cpp
    threading.cpp
    offscreen_camera.cpp
    offscreen_camera_config.cpp
    offscreen_rendering.cpp
    viewer.cpp
    viewer_branding.cpp
    viewer_connection_state.cpp
    viewer_sync_policy.cpp
    extended_params.cpp
    description_converter.cpp
    description_bundle.cpp
    mesh_uri_prep.cpp
    glb_visual_prep.cpp
    ascii_stl_convert.cpp
  )
else()
  set(MJR_SOURCE_FILES
    mujoco_env.cpp
    ros_two/ros_api.cpp
    ros_two/parameter_interface.cpp
    ros_two/plugin_utils.cpp
    ros_two/server_context.cpp
    ros_two/camera_stream_sink.cpp
    physics.cpp
    runtime_options.cpp
    sensor_hub.cpp
    server_context.cpp
    plugin_control_api.cpp
    offscreen_camera_publisher.cpp
    interface.cpp
    loading.cpp
    threading.cpp
    offscreen_camera.cpp
    offscreen_camera_config.cpp
    offscreen_rendering.cpp
    viewer.cpp
    viewer_branding.cpp
    viewer_connection_state.cpp
    viewer_sync_policy.cpp
    extended_params.cpp
    description_converter.cpp
    description_bundle.cpp
    mesh_uri_prep.cpp
    glb_visual_prep.cpp
    ascii_stl_convert.cpp
  )
endif()

if(WITH_GUI STREQUAL "ON")
  if(NOT _MUJOCO_RESOLVED_OFFSCREEN_BACKEND STREQUAL "GLFW")
    list(APPEND MJR_SOURCE_FILES glfw_dispatch.cc)
    list(APPEND MJR_SOURCE_FILES rendering/glfw_library.cpp)
  endif()
endif()

add_library(${PROJECT_NAME} SHARED
  $<TARGET_OBJECTS:lodepng>
  $<TARGET_OBJECTS:mujoco_ros_middleware>
  ${MJR_SOURCE_FILES}
)

if(WITH_GUI STREQUAL "ON")
  target_sources(${PROJECT_NAME} PRIVATE $<TARGET_OBJECTS:platform_ui_adapter>)
endif()

if(WITH_GUI STREQUAL "ON")
  target_compile_definitions(${PROJECT_NAME} PUBLIC GLFW=1)
endif()
if(BUILD_TESTING OR CATKIN_ENABLE_TESTING)
  target_compile_definitions(${PROJECT_NAME} PUBLIC MJR_BUILD_TESTING=1)
endif()

target_include_directories(${PROJECT_NAME}
  PUBLIC
    ${mujoco_include_DIRS}
    ${GLFW_INCLUDE_DIRS}
    $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
    $<BUILD_INTERFACE:${GENERATED_HEADERS_DIR}>
    $<INSTALL_INTERFACE:include>
)

target_include_directories(${PROJECT_NAME} SYSTEM PUBLIC
  ${catkin_INCLUDE_DIRS}
)

target_include_directories(${PROJECT_NAME} SYSTEM PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/../third_party/cgltf
  ${CMAKE_CURRENT_SOURCE_DIR}/../third_party/lodepng
)

# libGL.so must precede OSMesa on the link line. OSMesa exports gl*; if it
# loads first, GLFW's context cannot satisfy MuJoCo gladLoadGL.
if(WITH_GUI STREQUAL "ON")
  target_link_libraries(${PROJECT_NAME} PUBLIC
    "-Wl,--no-as-needed" "${MJR_LIBGL}" "-Wl,--as-needed")
endif()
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
  )
endif()

if(WITH_GUI STREQUAL "ON")
  target_link_libraries(${PROJECT_NAME} PRIVATE mujoco_ros::platform_ui_adapter)
endif()

if(MJR_WITH_STUDIO)
  # Attaches the Middleware Core to a Studio-owned simulation.
  add_library(mujoco_ros_studio_adapter OBJECT
    studio/studio_adapter.cpp
    studio/studio_control_backend.cpp
    studio/initial_load.cpp
    studio/studio_server.cpp
  )
  set_property(TARGET mujoco_ros_studio_adapter PROPERTY POSITION_INDEPENDENT_CODE ON)
  target_link_libraries(mujoco_ros_studio_adapter
    PUBLIC
      mujoco_ros_middleware
      mujoco_ros_render_core
      mujoco::studio
    PRIVATE
      project_option
      project_warning
  )

  # Installed so middleware-free and flavor executables compose the Core with Studio without recompiling the adapter.
  # Studio stays a private link: only the executable that calls LaunchStudio needs it.
  add_library(mujoco_ros_studio SHARED
    $<TARGET_OBJECTS:mujoco_ros_studio_adapter>
    studio/ros_studio_server.cpp
  )
  target_link_libraries(mujoco_ros_studio
    PUBLIC ${PROJECT_NAME}
    PRIVATE mujoco::studio project_option project_warning
  )

  # The ROS Simulation Server runs on the Studio host only.
  add_executable(mujoco_server mujoco_server_main.cpp)
  target_link_libraries(mujoco_server
    PRIVATE
      mujoco_ros_studio
      project_option
      project_warning
  )
endif()
