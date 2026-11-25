# Test-only physics owner: MujocoEnv with its legacy GLFW viewer, camera publication transport and RosAPI
# services. The Studio App is the only production physics owner; only test suites link this library. It is
# installed (with its headers under include/mujoco_ros_test_env) only when mujoco_ros is built with tests, so
# downstream test suites can link mujoco_ros::mujoco_ros_test_env (defined by mujoco_ros-extras.cmake).

if(ROS_VERSION EQUAL "1")
  set(MJR_TEST_ENV_FLAVOR_SOURCES
    src/ros_one/ros_api.cpp
    src/ros_one/parameter_interface.cpp
  )
else()
  set(MJR_TEST_ENV_FLAVOR_SOURCES
    src/ros_two/ros_api.cpp
    src/ros_two/parameter_interface.cpp
  )
endif()

add_library(mujoco_ros_test_env SHARED
  $<TARGET_OBJECTS:lodepng>
  src/mujoco_env.cpp
  src/physics.cpp
  src/threading.cpp
  src/loading.cpp
  src/interface.cpp
  src/offscreen_camera.cpp
  src/offscreen_camera_config.cpp
  src/offscreen_rendering.cpp
  src/viewer.cpp
  src/viewer_branding.cpp
  src/viewer_connection_state.cpp
  src/viewer_sync_policy.cpp
  ${MJR_TEST_ENV_FLAVOR_SOURCES}
)

target_include_directories(mujoco_ros_test_env PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/mujoco_ros_test_env>
)
target_include_directories(mujoco_ros_test_env SYSTEM PRIVATE
  ${PROJECT_SOURCE_DIR}/third_party/lodepng
)
target_compile_definitions(mujoco_ros_test_env PUBLIC MJR_BUILD_TESTING=1)

if(WITH_GUI STREQUAL "ON")
  target_sources(mujoco_ros_test_env PRIVATE
    src/glfw_adapter.cc
    src/platform_ui_adapter.cc
  )
  if(NOT _MUJOCO_RESOLVED_OFFSCREEN_BACKEND STREQUAL "GLFW")
    # render_core owns these process-wide GLFW statics when offscreen is GLFW.
    target_sources(mujoco_ros_test_env PRIVATE
      ${PROJECT_SOURCE_DIR}/src/glfw_dispatch.cc
      ${PROJECT_SOURCE_DIR}/src/rendering/glfw_library.cpp
    )
  endif()
  target_include_directories(mujoco_ros_test_env SYSTEM PRIVATE ${GLFW_INTERFACE_INCLUDE_DIRECTORIES})
  # libGL.so must precede OSMesa on the link line. OSMesa exports gl*; if it
  # loads first, GLFW's context cannot satisfy MuJoCo gladLoadGL.
  target_link_libraries(mujoco_ros_test_env PUBLIC
    "-Wl,--no-as-needed" "${MJR_LIBGL}" "-Wl,--as-needed")
  target_link_libraries(mujoco_ros_test_env PRIVATE ${GLFW})
endif()

target_link_libraries(mujoco_ros_test_env
  PUBLIC
    ${PROJECT_NAME}
  PRIVATE
    tinyxml2::tinyxml2
    project_option
    project_warning
)

if(ROS_VERSION EQUAL "1")
  add_dependencies(mujoco_ros_test_env ${PROJECT_NAME}_gencfg)
  install(TARGETS mujoco_ros_test_env
    LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  )
  install(DIRECTORY include/
    DESTINATION ${CATKIN_GLOBAL_INCLUDE_DESTINATION}/mujoco_ros_test_env
  )
else()
  install(TARGETS mujoco_ros_test_env
    LIBRARY DESTINATION lib
  )
  install(DIRECTORY include/
    DESTINATION include/mujoco_ros_test_env
  )
endif()
