# Studio ROS embed harness for in-process e2e suites. Installed (BUILD_TESTING only) so downstream test packages
# can link mujoco_ros::mujoco_ros_studio_test_support (defined by mujoco_ros-extras.cmake). ROS 2 only.

if(ROS_VERSION EQUAL "2")
  add_library(mujoco_ros_studio_test_support SHARED studio_ros_harness.cpp)
  target_link_libraries(mujoco_ros_studio_test_support
    PUBLIC mujoco_ros_studio
    PRIVATE project_option project_warning
  )
  install(TARGETS mujoco_ros_studio_test_support LIBRARY DESTINATION lib)
endif()
