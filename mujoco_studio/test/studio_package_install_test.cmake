# A consumer finds the installed mujoco_studio package, includes ConfigureStudio from it, and by
# default hashes the Studio tree installed with the package: a stamp for that tree matches and
# skips the build (even in a read-only MUJOCO_DIR), any other stamp needs a rebuild, which stops
# loudly when MUJOCO_DIR is not writable instead of compiling anything.
# usage: cmake -DPREFIX=<mujoco_studio install prefix> -DSOURCE_TREE=<package>/library
#   -DOUT_DIR=<scratch dir> -P studio_package_install_test.cmake
foreach(_var PREFIX SOURCE_TREE OUT_DIR)
  if(NOT ${_var})
    message(FATAL_ERROR "${_var} is required")
  endif()
endforeach()
set(_root "${OUT_DIR}/studio_package_install_test")
if(EXISTS "${_root}")
  execute_process(COMMAND chmod -R u+w "${_root}")
endif()
file(REMOVE_RECURSE "${_root}")
set(_mj "${_root}/mujoco")
file(MAKE_DIRECTORY "${_mj}/lib" "${_mj}/include/mujoco/studio/sim" "${_root}/fixture")
file(WRITE "${_mj}/lib/libmujoco.so.4.0.1" "")
file(WRITE "${_mj}/include/mujoco/mujoco.h" "")
file(WRITE "${_mj}/lib/libmujoco_studio.so" "")
file(WRITE "${_mj}/include/mujoco/studio/sim/sim_control.h" "")

execute_process(
  COMMAND bash -c "find . -type f ! -name 'README*' ! -path './build/*' | LC_ALL=C sort | xargs sha256sum | sha256sum | cut -d' ' -f1"
  WORKING_DIRECTORY "${SOURCE_TREE}" OUTPUT_VARIABLE _hash OUTPUT_STRIP_TRAILING_WHITESPACE RESULT_VARIABLE _rc)
if(NOT _rc EQUAL 0 OR _hash STREQUAL "")
  message(FATAL_ERROR "could not hash ${SOURCE_TREE}")
endif()

file(WRITE "${_root}/fixture/CMakeLists.txt" "
cmake_minimum_required(VERSION 3.16)
project(mujoco_nexus_sim LANGUAGES NONE)
add_library(mujoco::mujoco INTERFACE IMPORTED)
find_package(mujoco_studio REQUIRED)
include(ConfigureStudio)
file(WRITE \"\${CMAKE_BINARY_DIR}/studio_source_dir.txt\" \"\${MJR_STUDIO_SOURCE_DIR}\")
")

execute_process(COMMAND id -u OUTPUT_VARIABLE _uid OUTPUT_STRIP_TRAILING_WHITESPACE)
if(_uid STREQUAL "0")
  message(STATUS "running as root: a read-only MUJOCO_DIR cannot be simulated")
endif()

# EXPECT_ERR is empty when the configure must succeed. MUJOCO_DIR is read-only in both outcomes,
# so a succeeding configure proves the stamp match needed no write.
function(run_case NAME STAMP EXPECT_ERR)
  execute_process(COMMAND chmod -R u+w "${_mj}")
  file(WRITE "${_mj}/lib/mujoco_studio.stamp" "${STAMP}")
  execute_process(COMMAND chmod -R a-w "${_mj}")
  execute_process(
    COMMAND ${CMAKE_COMMAND} -E env --unset=MJR_STUDIO_BUILD_DIR --unset=MJR_STUDIO_DEPS_DIR
      ${CMAKE_COMMAND} -S "${_root}/fixture" -B "${_root}/${NAME}"
      -DCMAKE_PREFIX_PATH=${PREFIX} -DMUJOCO_DIR=${_mj}
    RESULT_VARIABLE _rc OUTPUT_VARIABLE _out ERROR_VARIABLE _err)
  if(EXPECT_ERR STREQUAL "")
    if(NOT _rc EQUAL 0)
      message(FATAL_ERROR "${NAME}: configure failed\n${_out}${_err}")
    endif()
    file(READ "${_root}/${NAME}/studio_source_dir.txt" _dir)
    get_filename_component(_dir "${_dir}" ABSOLUTE)
    get_filename_component(_prefix "${PREFIX}" ABSOLUTE)
    string(FIND "${_dir}" "${_prefix}/" _pos)
    if(NOT _pos EQUAL 0)
      message(FATAL_ERROR "${NAME}: Studio tree '${_dir}' is not the one installed under ${_prefix}")
    endif()
  else()
    if(_rc EQUAL 0)
      message(FATAL_ERROR "${NAME}: configure succeeded; the stale stamp must force a rebuild\n${_out}")
    endif()
    if(NOT _err MATCHES "${EXPECT_ERR}")
      message(FATAL_ERROR "${NAME}: failed for another reason\n${_out}${_err}")
    endif()
  endif()
endfunction()

run_case(installed_tree_match "pin=4.0.1\nsource_hash=${_hash}\n" "")
if(NOT _uid STREQUAL "0")
  run_case(installed_tree_wrong_hash "pin=4.0.1\nsource_hash=deadbeef\n" "not[ \n]+writable")
  run_case(installed_tree_wrong_pin "pin=0.0.0\nsource_hash=${_hash}\n" "not[ \n]+writable")
endif()
execute_process(COMMAND chmod -R u+w "${_mj}")
