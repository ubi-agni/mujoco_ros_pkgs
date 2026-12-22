cmake_minimum_required(VERSION 3.16 FATAL_ERROR)
project(mujoco_nexus_dds VERSION 2.2.0 LANGUAGES CXX)

if(DEFINED ENV{ROS_VERSION})
  set(ROS_VERSION $ENV{ROS_VERSION})
else()
  message(FATAL_ERROR "ROS_VERSION is not defined")
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(BUILD_FASTDDS "Build the FastDDS Control API server against plain FastDDS 3" OFF)

if(ROS_VERSION EQUAL 1)
  find_package(catkin REQUIRED)
  catkin_package()
else()
  find_package(ament_cmake REQUIRED)
endif()

if(BUILD_FASTDDS)
  if(ROS_VERSION EQUAL 1)
    message(FATAL_ERROR "BUILD_FASTDDS needs the ament_cmake (ROS-free overlay) build")
  endif()
  find_package(mujoco_nexus REQUIRED)
  find_package(mujoco_studio REQUIRED)
  # Its extras find plain FastDDS 3 and refuse a ROS FastDDS build.
  find_package(mujoco_nexus_dds_msgs REQUIRED)

  include(ConfigureStudio)

  set(MJR_DDS_WARNINGS -Wall -Wextra -Werror)
  set(MJR_DDS_FASTDDS_LIB_DIR "$<TARGET_LINKER_FILE_DIR:fastdds>")
  # ROS 2 ships its own libfastcdr.so.2 and a sourced ROS puts it on LD_LIBRARY_PATH. RPATH, unlike RUNPATH, is
  # searched before LD_LIBRARY_PATH, so the plain FastDDS build always wins.
  set(MJR_DDS_LINK_OPTIONS "LINKER:--disable-new-dtags")

  # The generated types are compiled here, once: everything else links this library for them.
  add_library(${PROJECT_NAME} SHARED
    src/control_api_adapter.cpp
    src/dds_config_source.cpp
    src/dds_time_publisher.cpp)
  target_include_directories(${PROJECT_NAME} PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)
  target_link_libraries(${PROJECT_NAME}
    PUBLIC mujoco_nexus::mujoco_nexus_studio fastdds fastcdr
    PRIVATE mujoco_nexus_dds_msgs::mujoco_nexus_dds_msgs)
  target_compile_options(${PROJECT_NAME} PRIVATE ${MJR_DDS_WARNINGS})
  target_link_options(${PROJECT_NAME} PRIVATE ${MJR_DDS_LINK_OPTIONS})
  set_target_properties(${PROJECT_NAME} PROPERTIES
    INSTALL_RPATH "${MJR_DDS_FASTDDS_LIB_DIR};$<TARGET_FILE_DIR:mujoco_nexus::mujoco_nexus_studio>"
    BUILD_RPATH "${MJR_DDS_FASTDDS_LIB_DIR}")

  add_executable(mujoco_nexus_dds_server src/mujoco_nexus_dds_main.cpp)
  target_link_libraries(mujoco_nexus_dds_server PRIVATE ${PROJECT_NAME} mujoco::studio)
  target_compile_options(mujoco_nexus_dds_server PRIVATE ${MJR_DDS_WARNINGS})
  target_link_options(mujoco_nexus_dds_server PRIVATE ${MJR_DDS_LINK_OPTIONS})
  set_target_properties(mujoco_nexus_dds_server PROPERTIES
    INSTALL_RPATH
      "${MJR_DDS_FASTDDS_LIB_DIR};$<TARGET_FILE_DIR:mujoco_nexus::mujoco_nexus_studio>;${CMAKE_INSTALL_PREFIX}/lib"
    BUILD_RPATH "${MJR_DDS_FASTDDS_LIB_DIR}")

  # A client with plain FastDDS and the generated types only: what a non-ROS, non-Nexus program needs.
  add_executable(mujoco_nexus_dds_client src/mujoco_nexus_dds_client.cpp)
  target_link_libraries(mujoco_nexus_dds_client PRIVATE mujoco_nexus_dds_msgs::mujoco_nexus_dds_msgs fastdds fastcdr)
  target_compile_options(mujoco_nexus_dds_client PRIVATE ${MJR_DDS_WARNINGS})
  target_link_options(mujoco_nexus_dds_client PRIVATE ${MJR_DDS_LINK_OPTIONS})
  set_target_properties(mujoco_nexus_dds_client PROPERTIES
    INSTALL_RPATH "${MJR_DDS_FASTDDS_LIB_DIR}"
    BUILD_RPATH "${MJR_DDS_FASTDDS_LIB_DIR}")

  install(DIRECTORY include/ DESTINATION include)
  install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME} LIBRARY DESTINATION lib)
  install(TARGETS mujoco_nexus_dds_server mujoco_nexus_dds_client RUNTIME DESTINATION lib/${PROJECT_NAME})

  if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)

    add_test(NAME DdsTargetDoesNotLinkRmwFastrtps
      COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/test/check_no_ros_fastrtps.sh
        ${MJR_DDS_FASTDDS_LIB_DIR}
        $<TARGET_FILE:mujoco_nexus_dds_server>
        $<TARGET_FILE:${PROJECT_NAME}>
        $<TARGET_FILE:mujoco_nexus_dds_client>)
    set_tests_properties(DdsTargetDoesNotLinkRmwFastrtps PROPERTIES TIMEOUT 30)

    # Studio host tests below need an X display (or Xvfb).
    set(MJR_DDS_TEST_HOME "${CMAKE_CURRENT_BINARY_DIR}/studio_home")
    file(MAKE_DIRECTORY "${MJR_DDS_TEST_HOME}")
    set(MJR_DDS_TEST_MODEL "${mujoco_nexus_DIR}/../assets/default_world.xml")

    add_test(NAME mujoco_nexus_dds_server_smoke
      COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/test/server_smoke_test.sh
        $<TARGET_FILE:mujoco_nexus_dds_server> ${MJR_DDS_TEST_MODEL})
    set_tests_properties(mujoco_nexus_dds_server_smoke PROPERTIES
      TIMEOUT 120
      ENVIRONMENT "HOME=${MJR_DDS_TEST_HOME}")

    add_test(NAME mujoco_nexus_dds_server_num_steps
      COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/test/num_steps_test.sh
        $<TARGET_FILE:mujoco_nexus_dds_server> ${MJR_DDS_TEST_MODEL})
    set_tests_properties(mujoco_nexus_dds_server_num_steps PROPERTIES
      TIMEOUT 150
      ENVIRONMENT "HOME=${MJR_DDS_TEST_HOME}")

    add_test(NAME InteropClientGetSimInfo
      COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/test/interop_client_test.sh
        $<TARGET_FILE:mujoco_nexus_dds_server> $<TARGET_FILE:mujoco_nexus_dds_client> ${MJR_DDS_TEST_MODEL})
    set_tests_properties(InteropClientGetSimInfo PROPERTIES
      TIMEOUT 120
      ENVIRONMENT "HOME=${MJR_DDS_TEST_HOME}")

    # The adapter against a live Studio host in this process.
    ament_add_gtest(control_api_adapter_test test/control_api_adapter_test.cpp TIMEOUT 180)
    target_compile_definitions(control_api_adapter_test PRIVATE
      TEST_MODEL_FILE="${MJR_DDS_TEST_MODEL}"
      TEST_STUDIO_HOME="${MJR_DDS_TEST_HOME}")
    # Generated headers only: the type support symbols come from the adapter library.
    target_include_directories(control_api_adapter_test PRIVATE
      $<TARGET_PROPERTY:mujoco_nexus_dds_msgs::mujoco_nexus_dds_msgs,INTERFACE_INCLUDE_DIRECTORIES>)
    target_link_libraries(control_api_adapter_test
      ${PROJECT_NAME} mujoco_nexus::mujoco_nexus_studio_test_support mujoco::studio)
    target_compile_options(control_api_adapter_test PRIVATE ${MJR_DDS_WARNINGS})
    target_link_options(control_api_adapter_test PRIVATE ${MJR_DDS_LINK_OPTIONS})
    set_target_properties(control_api_adapter_test PROPERTIES BUILD_RPATH "${MJR_DDS_FASTDDS_LIB_DIR}")
  endif()

  ament_export_targets(export_${PROJECT_NAME})
  ament_export_dependencies(mujoco_nexus mujoco_nexus_dds_msgs)
endif()

if(ROS_VERSION EQUAL 2)
  ament_package()
endif()
