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

if(ROS_VERSION EQUAL "1")
  set(MJR_SOURCE_FILES
    ros_one/plugin_utils.cpp
    ros_one/server_context.cpp
    ros_one/camera_stream_sink.cpp
    ros_one/description_source_resolve.cpp
    sensor_hub.cpp
    server_context.cpp
    offscreen_camera_publisher.cpp
  )
else()
  set(MJR_SOURCE_FILES
    ros_two/plugin_utils.cpp
    ros_two/server_context.cpp
    ros_two/camera_stream_sink.cpp
    ros_two/description_source_resolve.cpp
    sensor_hub.cpp
    server_context.cpp
    offscreen_camera_publisher.cpp
  )
endif()

add_library(${PROJECT_NAME} SHARED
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

target_link_libraries(${PROJECT_NAME}
  PUBLIC
   mujoco::mujoco
   mujoco_nexus::mujoco_nexus
   mujoco_nexus::mujoco_ros_render_core
  PRIVATE
   project_option
   project_warning
)
# Public headers expose FrameLease / RenderCore. Dependents must inherit the
# render_core link (ROS 1 SHARED + ld --as-needed does not follow PRIVATE).
get_target_property(_mjr_public_libs ${PROJECT_NAME} INTERFACE_LINK_LIBRARIES)
if(NOT _mjr_public_libs MATCHES "mujoco_nexus::mujoco_ros_render_core")
  message(FATAL_ERROR
    "mujoco_ros must PUBLIC-link mujoco_nexus::mujoco_ros_render_core (INTERFACE_LINK_LIBRARIES=${_mjr_public_libs})")
endif()
# Plugin packages that depend only on mujoco_ros reach the Middleware Core headers and symbols through this link.
if(NOT _mjr_public_libs MATCHES "mujoco_nexus::mujoco_nexus")
  message(FATAL_ERROR
    "mujoco_ros must PUBLIC-link mujoco_nexus::mujoco_nexus (INTERFACE_LINK_LIBRARIES=${_mjr_public_libs})")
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

# The ROS flavor of the Studio host: advertises the ROS API over the Handle* bodies of mujoco_nexus_studio.
add_library(mujoco_ros_studio SHARED
  studio/ros_studio_server.cpp
  studio/ros_package_resolver.cpp
)
target_link_libraries(mujoco_ros_studio
  PUBLIC ${PROJECT_NAME} mujoco_nexus::mujoco_nexus_studio
  PRIVATE project_option project_warning
)
# The ROS flavors resolve package:// URIs; mujoco_nexus does not (PackageResolver).
if(ROS_VERSION EQUAL 2)
  target_link_libraries(mujoco_ros_studio PRIVATE ament_index_cpp::ament_index_cpp)
endif()

# The ROS Simulation Server runs on the Studio host only.
add_executable(mujoco_server mujoco_server_main.cpp)
target_link_libraries(mujoco_server
  PRIVATE
    mujoco_ros_studio
    project_option
    project_warning
)
