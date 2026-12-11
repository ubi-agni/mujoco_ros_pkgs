# Only the package with MJR_STAGE_STUDIO_LIBRARY=ON stages libmujoco_studio.so; the default is ON
# for mujoco_nexus and OFF for every other project.
# usage: cmake -DOUT_DIR=<scratch dir> -P studio_stage_owner_test.cmake
if(NOT OUT_DIR)
  message(FATAL_ERROR "OUT_DIR is required")
endif()
set(_root "${OUT_DIR}/studio_stage_owner_test")
file(REMOVE_RECURSE "${_root}")
set(_mj "${_root}/mujoco")
set(_src "${_root}/tree")
file(MAKE_DIRECTORY "${_mj}/lib" "${_mj}/include/mujoco/studio/sim" "${_src}")
file(WRITE "${_mj}/lib/libmujoco.so.4.0.1" "")
file(WRITE "${_mj}/include/mujoco/mujoco.h" "")
file(WRITE "${_mj}/lib/libmujoco_studio.so" "")
file(WRITE "${_mj}/include/mujoco/studio/sim/sim_control.h" "")
file(WRITE "${_src}/b.cc" "beta\n")
execute_process(
  COMMAND bash -c "find . -type f ! -name 'README*' ! -path './build/*' | LC_ALL=C sort | xargs sha256sum | sha256sum | cut -d' ' -f1"
  WORKING_DIRECTORY "${_src}" OUTPUT_VARIABLE _hash OUTPUT_STRIP_TRAILING_WHITESPACE)
file(WRITE "${_mj}/lib/mujoco_studio.stamp" "pin=4.0.1\nsource_hash=${_hash}\n")

function(run_case NAME PROJECT EXPECT)
  set(_dir "${_root}/${NAME}_src")
  file(MAKE_DIRECTORY "${_dir}")
  file(WRITE "${_dir}/CMakeLists.txt" "
cmake_minimum_required(VERSION 3.16)
project(${PROJECT} LANGUAGES NONE)
add_library(mujoco::mujoco INTERFACE IMPORTED)
list(APPEND CMAKE_MODULE_PATH \"${CMAKE_CURRENT_LIST_DIR}/../cmake\")
include(ConfigureStudio)
")
  execute_process(
    COMMAND ${CMAKE_COMMAND} -S "${_dir}" -B "${_root}/${NAME}"
      -DMUJOCO_DIR=${_mj} -DMJR_STUDIO_SOURCE_DIR=${_src} ${ARGN}
    RESULT_VARIABLE _rc OUTPUT_VARIABLE _out ERROR_VARIABLE _err)
  if(NOT _rc EQUAL 0)
    message(FATAL_ERROR "${NAME}: configure failed\n${_out}${_err}")
  endif()
  file(STRINGS "${_root}/${NAME}/CMakeCache.txt" _probe REGEX "^MJR_STUDIO_WILL_STAGE:")
  if(NOT _probe MATCHES "=${EXPECT}$")
    message(FATAL_ERROR "${NAME}: expected MJR_STUDIO_WILL_STAGE=${EXPECT}, got '${_probe}'")
  endif()
endfunction()

run_case(owner_default mujoco_nexus ON)
run_case(ros_default mujoco_ros OFF)
run_case(consumer_default mujoco_nexus_sim OFF)
run_case(owner_off mujoco_nexus OFF -DMJR_STAGE_STUDIO_LIBRARY=OFF)
run_case(consumer_on mujoco_nexus_sim ON -DMJR_STAGE_STUDIO_LIBRARY=ON)
