# Contract: the middleware-free Studio server lives in package mujoco_nexus_sim, depends on mujoco_nexus and
# mujoco_studio only, and no mujoco_sim package is left behind.
# usage: cmake -P nexus_sim_package_test.cmake
get_filename_component(REPO "${CMAKE_CURRENT_LIST_DIR}/../.." ABSOLUTE)

function(fail msg)
  message(FATAL_ERROR "nexus_sim_package: ${msg}")
endfunction()

set(_pkg "${REPO}/mujoco_nexus_sim")
foreach(_f package.xml CMakeLists.txt src/mujoco_server_main.cpp test/mujoco_server_smoke_test.sh
    test/option_test.cmake test/resources/minimal_world.xml test/resources/two_link_robot.urdf)
  if(NOT EXISTS "${_pkg}/${_f}")
    fail("${_pkg}/${_f} is missing")
  endif()
endforeach()
if(EXISTS "${REPO}/mujoco_sim")
  fail("${REPO}/mujoco_sim must not exist next to mujoco_nexus_sim")
endif()

file(READ "${_pkg}/package.xml" _manifest)
if(NOT _manifest MATCHES "<name>mujoco_nexus_sim</name>")
  fail("package.xml name is not mujoco_nexus_sim")
endif()
foreach(_dep mujoco_nexus mujoco_studio)
  if(NOT _manifest MATCHES "<depend>${_dep}</depend>")
    fail("package.xml lacks <depend>${_dep}</depend>")
  endif()
endforeach()
if(_manifest MATCHES "<[a-z_]*depend[^>]*>mujoco_ros[a-z_]*</")
  fail("package.xml must not depend on any mujoco_ros* package")
endif()

file(READ "${_pkg}/CMakeLists.txt" _cmake)
if(NOT _cmake MATCHES "project\\(mujoco_nexus_sim ")
  fail("CMakeLists.txt project is not mujoco_nexus_sim")
endif()
if(_cmake MATCHES "mujoco_ros")
  fail("CMakeLists.txt must not mention mujoco_ros (find_package, catkin component or source path)")
endif()
if(_cmake MATCHES "mujoco_sim")
  fail("CMakeLists.txt still names mujoco_sim")
endif()
if(NOT _cmake MATCHES "test/resources")
  fail("the smoke test must use the package's own test/resources")
endif()

message(STATUS "nexus_sim_package: PASS")
