# A consumer finds the installed mujoco_studio package, includes ConfigureStudio from it, and by
# default hashes the Studio tree installed with the package: a stamp written by the install script
# from the source tree matches, any other stamp is rejected.
# usage: cmake -DPREFIX=<mujoco_studio install prefix> -DSOURCE_TREE=<package>/library
#   -DOUT_DIR=<scratch dir> -P studio_package_install_test.cmake
foreach(_var PREFIX SOURCE_TREE OUT_DIR)
  if(NOT ${_var})
    message(FATAL_ERROR "${_var} is required")
  endif()
endforeach()
set(_root "${OUT_DIR}/studio_package_install_test")
file(REMOVE_RECURSE "${_root}")
set(_mj "${_root}/mujoco")
file(MAKE_DIRECTORY "${_mj}/lib" "${_mj}/include/mujoco/studio/sim" "${_root}/fixture")
file(WRITE "${_mj}/lib/libmujoco_studio.so" "")
file(WRITE "${_mj}/include/mujoco/studio/sim/sim_control.h" "")

execute_process(
  COMMAND bash -c "find . -type f ! -name 'README*' ! -name install_studio_library.sh ! -path './build/*' | LC_ALL=C sort | xargs sha256sum | sha256sum | cut -d' ' -f1"
  WORKING_DIRECTORY "${SOURCE_TREE}" OUTPUT_VARIABLE _hash OUTPUT_STRIP_TRAILING_WHITESPACE RESULT_VARIABLE _rc)
if(NOT _rc EQUAL 0 OR _hash STREQUAL "")
  message(FATAL_ERROR "could not hash ${SOURCE_TREE}")
endif()

file(WRITE "${_root}/fixture/CMakeLists.txt" "
cmake_minimum_required(VERSION 3.16)
project(mujoco_sim LANGUAGES NONE)
add_library(mujoco::mujoco INTERFACE IMPORTED)
find_package(mujoco_studio REQUIRED)
include(ConfigureStudio)
file(WRITE \"\${CMAKE_BINARY_DIR}/studio_source_dir.txt\" \"\${MJR_STUDIO_SOURCE_DIR}\")
")

function(run_case NAME STAMP EXPECT_ERR)
  file(WRITE "${_mj}/lib/mujoco_studio.stamp" "${STAMP}")
  execute_process(
    COMMAND ${CMAKE_COMMAND} -S "${_root}/fixture" -B "${_root}/${NAME}"
      -DCMAKE_PREFIX_PATH=${PREFIX} -DMUJOCO_DIR=${_mj} -DWITH_STUDIO=ON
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
      message(FATAL_ERROR "${NAME}: configure succeeded; the stamp must be rejected\n${_out}")
    endif()
    if(NOT _err MATCHES "${EXPECT_ERR}")
      message(FATAL_ERROR "${NAME}: failed for another reason\n${_out}${_err}")
    endif()
  endif()
endfunction()

run_case(installed_tree_match "pin=4.0.1\nsource_hash=${_hash}\n" "")
run_case(installed_tree_wrong_hash "pin=4.0.1\nsource_hash=deadbeef\n" "source_hash")
