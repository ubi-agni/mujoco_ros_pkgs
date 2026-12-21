find_package(Eigen3 REQUIRED)
find_package(mujoco_ros_testing_utils REQUIRED)

if(ROS_VERSION EQUAL 1)
  find_package(rostest REQUIRED)

  # Master-free unit: compile stream + hub sources only. Linking ${PROJECT_NAME}
  # pulls libmujoco_ros / plugin NodeHandle paths that advertise against a ROS
  # master and hang with Connection refused when none is running.
  # Use find_package(roscpp) so rostime/serialization/cpp_common come transitively
  # — hand-picking DSOs one-by-one fails the next link on CI.
  find_package(roscpp REQUIRED)
  find_library(MJR_ROS1_ROSLIB_LIBRARY NAMES roslib PATHS ${catkin_LIBRARY_DIRS})
  find_library(MJR_ROS1_ROSCONSOLE_LIBRARY NAMES rosconsole PATHS ${catkin_LIBRARY_DIRS})
  if(NOT MJR_ROS1_ROSLIB_LIBRARY OR NOT MJR_ROS1_ROSCONSOLE_LIBRARY)
    message(FATAL_ERROR "sensor_stream_test (ROS1) requires roslib and rosconsole")
  endif()
  catkin_add_gtest(sensor_stream_test
    sensor_stream_test.cpp
    ../src/native_sensor_streams.cpp
    ../src/compound_sensors.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../mujoco_ros/src/sensor_hub.cpp
  )
  target_include_directories(sensor_stream_test PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../include
  )
  target_include_directories(sensor_stream_test SYSTEM PRIVATE
    ${catkin_INCLUDE_DIRS}
    ${roscpp_INCLUDE_DIRS}
  )
  target_link_libraries(sensor_stream_test
    gtest_main
    mujoco::mujoco
    ${roscpp_LIBRARIES}
    ${MJR_ROS1_ROSLIB_LIBRARY}
    ${MJR_ROS1_ROSCONSOLE_LIBRARY}
  )
elseif(ROS_VERSION EQUAL 2)
  # The sensors e2e runs the ROS Simulation Server in-process (StudioRosHarness); Studio is ROS 2 only.
  if(NOT TARGET mujoco_ros::mujoco_ros_studio_test_support)
    message(FATAL_ERROR
      "mujoco_ros::mujoco_ros_studio_test_support is missing: build mujoco_ros with tests to install the Studio harness")
  endif()

  set(MJR_SENSORS_STUDIO_TEST_HOME "${CMAKE_CURRENT_BINARY_DIR}/studio_home")
  file(MAKE_DIRECTORY "${MJR_SENSORS_STUDIO_TEST_HOME}")

  ament_add_gtest(mujoco_sensors_test mujoco_sensors_test.cpp TIMEOUT 600)

  target_compile_definitions(mujoco_sensors_test PRIVATE
    TEST_STUDIO_HOME="${MJR_SENSORS_STUDIO_TEST_HOME}"
  )

  target_link_libraries(mujoco_sensors_test
    ${PROJECT_NAME}
    mujoco_ros::mujoco_ros_studio_test_support
    Eigen3::Eigen
  )

  ament_target_dependencies(mujoco_sensors_test
    ament_index_cpp
    geometry_msgs
    mujoco_ros_testing_utils
    mujoco_ros_msgs
    rclcpp
    tf2
    tf2_geometry_msgs
  )

  ament_add_gtest(mujoco_compound_sensors_test mujoco_compound_sensors_test.cpp TIMEOUT 180)

  target_compile_definitions(mujoco_compound_sensors_test PRIVATE
    TEST_STUDIO_HOME="${MJR_SENSORS_STUDIO_TEST_HOME}"
  )

  target_link_libraries(mujoco_compound_sensors_test
    ${PROJECT_NAME}
    mujoco_ros::mujoco_ros_studio_test_support
  )

  ament_target_dependencies(mujoco_compound_sensors_test
    ament_index_cpp
    geometry_msgs
    mujoco_ros_testing_utils
    mujoco_ros_msgs
    nav_msgs
    rclcpp
    sensor_msgs
  )

  ament_add_gtest(sensor_stream_test
    sensor_stream_test.cpp
  )

  target_link_libraries(sensor_stream_test
    ${PROJECT_NAME}
  )

  ament_target_dependencies(sensor_stream_test
    rclcpp
    mujoco_ros_msgs
  )

  if(BUILD_PYTHON_BINDINGS)
    # MujocoEnv hosts Studio, which persists its settings in $HOME/.mujoco.ini.
    set(SENSORS_STUDIO_HOME "${CMAKE_CURRENT_BINARY_DIR}/studio_home")
    file(MAKE_DIRECTORY "${SENSORS_STUDIO_HOME}")
    add_launch_test(launch/sensor_stream_python.test.py
      TARGET sensor_stream_python_test
      ARGS
        "test_script:=${CMAKE_CURRENT_SOURCE_DIR}/test_sensor_stream_python.py"
        "python_module_path:=$<TARGET_FILE_DIR:pymujoco_ros_sensors>"
        "python_package_path:=${PROJECT_SOURCE_DIR}/python/src"
        "studio_home:=${SENSORS_STUDIO_HOME}"
      TIMEOUT 180
    )
  endif()
endif()
