cmake_minimum_required(VERSION 3.16 FATAL_ERROR)
project(mujoco_studio VERSION 2.1.0 LANGUAGES NONE)

# This package builds nothing itself: consumers include ConfigureStudio, which builds
# libmujoco_studio.so from library/ into MUJOCO_DIR at configure time when the stamp there does not
# match. The package installs the tree and the ConfigureStudio modules.

# Plain CMake on purpose: neither catkin nor ament_cmake, so the package builds without a ROS environment.
# Both ROS build tools still consume it: catkin_tools and colcon build `cmake` packages, and the ament marker
# below keeps it discoverable by the ament index. An ament_cmake/catkin build would ship that tool's own config
# (and break a build in a non-ROS environment), so do not switch the build type back.
set(_mjs_share_dir share/${PROJECT_NAME})

# ConfigureStudio hashes the library/ directory next to its own cmake/ directory, so the two keep
# their relative layout in the install space.
install(FILES cmake/ConfigureStudio.cmake cmake/BuildStudioLibrary.cmake
  DESTINATION ${_mjs_share_dir}/cmake)
install(DIRECTORY library DESTINATION ${_mjs_share_dir})
install(FILES README.md DESTINATION ${_mjs_share_dir})

include(CTest)
if(BUILD_TESTING)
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

install(FILES cmake/mujoco_studioConfig.cmake DESTINATION ${_mjs_share_dir}/cmake)
install(FILES package.xml DESTINATION ${_mjs_share_dir})
# Ament index marker, so `ros2 pkg prefix` and ament_index lookups find the package.
file(WRITE ${CMAKE_CURRENT_BINARY_DIR}/ament_marker "")
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/ament_marker
  DESTINATION share/ament_index/resource_index/packages RENAME ${PROJECT_NAME})
