cmake_minimum_required(VERSION 3.16 FATAL_ERROR)
project(mujoco_studio VERSION 2.1.0 LANGUAGES NONE)

# This package builds nothing itself: consumers include ConfigureStudio, which builds
# libmujoco_studio.so from library/ into MUJOCO_DIR at configure time when the stamp there does not
# match. The package installs the tree and the ConfigureStudio modules.

if(DEFINED ENV{ROS_VERSION})
  set(ROS_VERSION $ENV{ROS_VERSION})
else()
  message(FATAL_ERROR "ROS_VERSION is not defined")
endif()

if(ROS_VERSION EQUAL 1)
  find_package(catkin REQUIRED)
  catkin_package(CFG_EXTRAS mujoco_studio-extras.cmake)
  set(_mjs_share_dir ${CATKIN_PACKAGE_SHARE_DESTINATION})
else()
  find_package(ament_cmake REQUIRED)
  set(_mjs_share_dir share/${PROJECT_NAME})
endif()

# ConfigureStudio hashes the library/ directory next to its own cmake/ directory, so the two keep
# their relative layout in the install space.
install(FILES cmake/ConfigureStudio.cmake cmake/BuildStudioLibrary.cmake
  DESTINATION ${_mjs_share_dir}/cmake)
install(DIRECTORY library DESTINATION ${_mjs_share_dir})
install(FILES README.md DESTINATION ${_mjs_share_dir})

if(BUILD_TESTING OR CATKIN_ENABLE_TESTING)
  foreach(_contract
      studio_stamp_config
      studio_stage_owner
      studio_bindings_config
      studio_package_layout
      nexus_sim_package)
    add_test(NAME ${_contract}_contract
      COMMAND ${CMAKE_COMMAND} -DOUT_DIR=${CMAKE_CURRENT_BINARY_DIR}
        -P ${CMAKE_CURRENT_SOURCE_DIR}/test/${_contract}_test.cmake
    )
    set_tests_properties(${_contract}_contract PROPERTIES TIMEOUT 120)
  endforeach()

  # Runs against the install space, so it needs the package installed first (colcon does that).
  add_test(NAME studio_package_install_contract
    COMMAND ${CMAKE_COMMAND} -DPREFIX=${CMAKE_INSTALL_PREFIX}
      -DSOURCE_TREE=${CMAKE_CURRENT_SOURCE_DIR}/library -DOUT_DIR=${CMAKE_CURRENT_BINARY_DIR}
      -P ${CMAKE_CURRENT_SOURCE_DIR}/test/studio_package_install_test.cmake
  )
  set_tests_properties(studio_package_install_contract PROPERTIES TIMEOUT 60)
endif()

if(ROS_VERSION EQUAL 2)
  configure_file(cmake/mujoco_studio-extras.cmake.installspace.in
    ${CMAKE_CURRENT_BINARY_DIR}/mujoco_studio-extras.cmake @ONLY)
  ament_package(CONFIG_EXTRAS ${CMAKE_CURRENT_BINARY_DIR}/mujoco_studio-extras.cmake)
endif()
