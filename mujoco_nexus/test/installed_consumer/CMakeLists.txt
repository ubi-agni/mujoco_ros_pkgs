cmake_minimum_required(VERSION 3.16)
project(mujoco_nexus_installed_consumer LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(mujoco_nexus REQUIRED)
if(NOT TARGET mujoco::mujoco)
  message(FATAL_ERROR "mujoco_nexus did not define mujoco::mujoco")
endif()

get_target_property(_mujoco_location mujoco::mujoco IMPORTED_LOCATION)
get_filename_component(_mujoco_location "${_mujoco_location}" REALPATH)
get_filename_component(_expected_root "${EXPECTED_MUJOCO_DIR}" REALPATH)
string(FIND "${_mujoco_location}" "${_expected_root}/lib/" _prefix_at)
if(NOT _prefix_at EQUAL 0)
  message(FATAL_ERROR
    "mujoco::mujoco resolves to '${_mujoco_location}', expected a library under '${_expected_root}/lib'")
endif()

add_executable(installed_consumer main.cpp)
target_link_libraries(installed_consumer PRIVATE mujoco_nexus::mujoco_nexus)
