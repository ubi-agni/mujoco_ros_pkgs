find_package(mujoco_ros_testing_utils REQUIRED)

if(ROS_VERSION EQUAL 1)
  find_package(rostest REQUIRED)

  add_rostest_gtest(mocap_context_test
    launch/mocap_context_test.test
    mocap_context_test.cpp
  )
  add_dependencies(mocap_context_test
    ${${PROJECT_NAME}_EXPORTED_TARGETS}
    ${catkin_EXPORTED_TARGETS}
  )
  target_link_libraries(mocap_context_test
    ${PROJECT_NAME}
    ${catkin_LIBRARIES}
  )
  target_include_directories(mocap_context_test SYSTEM PRIVATE ${catkin_INCLUDE_DIRS})
elseif(ROS_VERSION EQUAL 2)
  # The mocap e2e runs the ROS Simulation Server in-process (StudioRosHarness); Studio is ROS 2 only.
  if(NOT TARGET mujoco_ros::mujoco_ros_studio_test_support)
    message(FATAL_ERROR
      "mujoco_ros::mujoco_ros_studio_test_support is missing: build mujoco_ros with tests to install the Studio harness")
  endif()

  set(MJR_MOCAP_STUDIO_TEST_HOME "${CMAKE_CURRENT_BINARY_DIR}/studio_home")
  file(MAKE_DIRECTORY "${MJR_MOCAP_STUDIO_TEST_HOME}")

  ament_add_gtest(mocap_test mocap_test.cpp TIMEOUT 120)

  target_compile_definitions(mocap_test PRIVATE
    TEST_STUDIO_HOME="${MJR_MOCAP_STUDIO_TEST_HOME}"
  )

  target_link_libraries(mocap_test
    ${PROJECT_NAME}
    mujoco_ros::mujoco_ros_studio_test_support
  )

  ament_target_dependencies(mocap_test
    ament_index_cpp
    mujoco_ros
    mujoco_ros_msgs
    mujoco_ros_testing_utils
    rclcpp
  )

  ament_add_gtest(mocap_context_test mocap_context_test.cpp)
  target_link_libraries(mocap_context_test ${PROJECT_NAME})
  ament_target_dependencies(mocap_context_test mujoco_ros rclcpp)
endif()
