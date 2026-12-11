cmake_minimum_required(VERSION 3.16 FATAL_ERROR)
project(mujoco_nexus_dds_msgs VERSION 2.2.0 LANGUAGES NONE)

if(DEFINED ENV{ROS_VERSION})
  set(ROS_VERSION $ENV{ROS_VERSION})
else()
  message(FATAL_ERROR "ROS_VERSION is not defined")
endif()

option(BUILD_FASTDDS "Generate the FastDDS C++ types from the IDL with fastddsgen" OFF)

if(ROS_VERSION EQUAL 1)
  find_package(catkin REQUIRED)
  catkin_package()
else()
  find_package(ament_cmake REQUIRED)
endif()

install(DIRECTORY idl DESTINATION share/${PROJECT_NAME})

if(BUILD_FASTDDS)
  if(ROS_VERSION EQUAL 1)
    message(FATAL_ERROR "BUILD_FASTDDS needs the ament_cmake (ROS-free overlay) build")
  endif()
  find_program(FASTDDSGEN fastddsgen)
  if(NOT FASTDDSGEN)
    message(FATAL_ERROR "BUILD_FASTDDS=ON needs fastddsgen 4.x (the generator for plain FastDDS 3) on PATH")
  endif()

  set(_idl_dir ${CMAKE_CURRENT_SOURCE_DIR}/idl)
  set(_gen_dir ${CMAKE_CURRENT_BINARY_DIR}/include/${PROJECT_NAME})
  set(_idl_files)
  set(_outputs)
  set(_sources)
  foreach(_idl Common Control RuntimeOptions Step)
    list(APPEND _idl_files ${_idl_dir}/${_idl}.idl)
    foreach(_suffix .hpp CdrAux.hpp CdrAux.ipp PubSubTypes.hpp TypeObjectSupport.hpp)
      list(APPEND _outputs ${_gen_dir}/${_idl}${_suffix})
    endforeach()
    foreach(_suffix PubSubTypes.cxx TypeObjectSupport.cxx)
      list(APPEND _outputs ${_gen_dir}/${_idl}${_suffix})
      list(APPEND _sources ${_idl}${_suffix})
    endforeach()
  endforeach()

  add_custom_command(
    OUTPUT ${_outputs}
    COMMAND ${CMAKE_COMMAND} -E make_directory ${_gen_dir}
    COMMAND ${FASTDDSGEN} -replace -cs -no-dependencies -I ${_idl_dir} -d ${_gen_dir} ${_idl_files}
    DEPENDS ${_idl_files}
    COMMENT "Generating FastDDS types from IDL"
    VERBATIM
  )
  add_custom_target(${PROJECT_NAME}_generate ALL DEPENDS ${_outputs})

  # No FastDDS link here: the consumer compiles the generated sources against plain FastDDS 3 (see extras).
  add_library(${PROJECT_NAME} INTERFACE)
  add_dependencies(${PROJECT_NAME} ${PROJECT_NAME}_generate)
  target_include_directories(${PROJECT_NAME} INTERFACE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}/include>
    $<INSTALL_INTERFACE:include>)
  foreach(_source ${_sources})
    target_sources(${PROJECT_NAME} INTERFACE
      $<BUILD_INTERFACE:${_gen_dir}/${_source}>
      $<INSTALL_INTERFACE:$<INSTALL_PREFIX>/include/${PROJECT_NAME}/${_source}>)
  endforeach()
  target_link_libraries(${PROJECT_NAME} INTERFACE fastdds fastcdr)

  install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME})
  install(DIRECTORY ${_gen_dir}/ DESTINATION include/${PROJECT_NAME})
endif()

if((ROS_VERSION EQUAL 1 AND CATKIN_ENABLE_TESTING) OR (ROS_VERSION EQUAL 2 AND BUILD_TESTING))
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  # Drift sources are read as text from the sibling packages; nothing links them.
  get_filename_component(_package_dir ${CMAKE_CURRENT_SOURCE_DIR} REALPATH)
  get_filename_component(_repo ${_package_dir} DIRECTORY)
  foreach(_check
      RuntimeOptionsIdlMatchesCpp
      SetPauseIdlMatchesRosFields
      ControlIdlMatchesStudioRosApi
      NoRenderBackpressureInIdl)
    add_test(NAME ${_check}
      COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/idl_drift_test.py ${_check}
        --idl-dir ${CMAKE_CURRENT_SOURCE_DIR}/idl
        --runtime-options-hpp ${_repo}/mujoco_nexus/include/mujoco_nexus/runtime_options.hpp
        --ros-msgs-dir ${_repo}/mujoco_ros_msgs
        --ros-server-cpp ${_repo}/mujoco_ros/src/studio/ros_studio_server.cpp)
  endforeach()
endif()

if(ROS_VERSION EQUAL 2)
  configure_file(cmake/${PROJECT_NAME}-extras.cmake.in ${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}-extras.cmake @ONLY)
  if(BUILD_FASTDDS)
    ament_export_targets(export_${PROJECT_NAME})
  endif()
  ament_package(CONFIG_EXTRAS ${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}-extras.cmake)
endif()
