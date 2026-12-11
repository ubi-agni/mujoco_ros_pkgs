cmake_minimum_required(VERSION 3.16 FATAL_ERROR)
project(mujoco_nexus_sim VERSION 2.1.0 LANGUAGES CXX)

if(DEFINED ENV{ROS_VERSION})
  set(ROS_VERSION $ENV{ROS_VERSION})
else()
  message(FATAL_ERROR "ROS_VERSION is not defined")
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(BUILD_MIDDLEWARE_FREE "Build and install the plain mujoco_server (Studio without a middleware flavor)" OFF)

if(ROS_VERSION EQUAL 1)
  find_package(catkin REQUIRED COMPONENTS mujoco_nexus mujoco_studio)
  catkin_package()
else()
  find_package(ament_cmake REQUIRED)
endif()

if(BUILD_MIDDLEWARE_FREE)
  if(ROS_VERSION EQUAL 2)
    find_package(mujoco_nexus REQUIRED)
    find_package(mujoco_studio REQUIRED)
  endif()

  include(ConfigureStudio)

  add_executable(mujoco_server src/mujoco_server_main.cpp)
  target_link_libraries(mujoco_server PRIVATE mujoco_nexus::mujoco_nexus_studio mujoco::studio)
  target_compile_options(mujoco_server PRIVATE -Wall -Wextra -Werror)
  # Finds the host libraries, and the libmujoco.so mujoco_nexus stages beside them, without LD_LIBRARY_PATH.
  set_target_properties(mujoco_server PROPERTIES
    INSTALL_RPATH "$<TARGET_FILE_DIR:mujoco_nexus::mujoco_nexus_studio>")

  if(ROS_VERSION EQUAL 1)
    install(TARGETS mujoco_server RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
  else()
    install(TARGETS mujoco_server RUNTIME DESTINATION lib/${PROJECT_NAME})
  endif()
endif()

if(BUILD_TESTING)
  add_test(NAME mujoco_nexus_sim_option
    COMMAND ${CMAKE_COMMAND}
      -DSOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR}
      -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}/option_test
      -DCMAKE_PREFIX_PATH=${CMAKE_PREFIX_PATH}
      -P ${CMAKE_CURRENT_SOURCE_DIR}/test/option_test.cmake
  )
  set_tests_properties(mujoco_nexus_sim_option PROPERTIES TIMEOUT 120)

  if(BUILD_MIDDLEWARE_FREE)
    set(MJR_SIM_TEST_HOME "${CMAKE_CURRENT_BINARY_DIR}/studio_home")
    file(MAKE_DIRECTORY "${MJR_SIM_TEST_HOME}")
    set(MJR_SIM_RESOURCES_DIR "${CMAKE_CURRENT_SOURCE_DIR}/test/resources")
    add_test(NAME mujoco_server_smoke
      COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/test/mujoco_server_smoke_test.sh
        $<TARGET_FILE:mujoco_server> ${MJR_SIM_RESOURCES_DIR}
    )
    set_tests_properties(mujoco_server_smoke PROPERTIES
      TIMEOUT 120
      ENVIRONMENT "HOME=${MJR_SIM_TEST_HOME}"
    )
  endif()
endif()

if(ROS_VERSION EQUAL 2)
  ament_package()
endif()
