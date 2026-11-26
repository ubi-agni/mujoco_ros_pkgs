# ConfigureStudio must reject a Studio library whose stamp is missing, pinned to another MuJoCo,
# or built from a different vendored tree. The expected hash comes from the shell command
# documented in ConfigureStudio.cmake, which the install script runs too.
# usage: cmake -DOUT_DIR=<scratch dir> -P studio_stamp_config_test.cmake
if(NOT OUT_DIR)
  message(FATAL_ERROR "OUT_DIR is required")
endif()
set(_root "${OUT_DIR}/studio_stamp_config_test")
file(REMOVE_RECURSE "${_root}")
set(_mj "${_root}/mujoco")
set(_src "${_root}/tree")
file(MAKE_DIRECTORY "${_mj}/lib" "${_mj}/include/mujoco/studio/sim" "${_src}/patches" "${_src}/build")
file(WRITE "${_mj}/lib/libmujoco_studio.so" "")
file(WRITE "${_mj}/include/mujoco/studio/sim/sim_control.h" "")
file(WRITE "${_src}/patches/a.patch" "alpha\n")
file(WRITE "${_src}/b.cc" "beta\n")
# Excluded from the hash: must not change it.
file(WRITE "${_src}/README.md" "ignored\n")
file(WRITE "${_src}/install_studio_library.sh" "ignored\n")
file(WRITE "${_src}/build/obj.o" "ignored\n")

execute_process(
  COMMAND bash -c "find . -type f ! -name 'README*' ! -name install_studio_library.sh ! -path './build/*' | LC_ALL=C sort | xargs sha256sum | sha256sum | cut -d' ' -f1"
  WORKING_DIRECTORY "${_src}" OUTPUT_VARIABLE _hash OUTPUT_STRIP_TRAILING_WHITESPACE RESULT_VARIABLE _rc)
if(NOT _rc EQUAL 0 OR _hash STREQUAL "")
  message(FATAL_ERROR "could not compute reference hash")
endif()

file(MAKE_DIRECTORY "${_root}/fixture")
file(WRITE "${_root}/fixture/CMakeLists.txt" "
cmake_minimum_required(VERSION 3.16)
project(mujoco_ros LANGUAGES NONE)
add_library(mujoco::mujoco INTERFACE IMPORTED)
list(APPEND CMAKE_MODULE_PATH \"${CMAKE_CURRENT_LIST_DIR}/../cmake\")
include(ConfigureStudio)
")

function(run_case NAME STAMP EXPECT_ERR)
  if(STAMP STREQUAL "NONE")
    file(REMOVE "${_mj}/lib/mujoco_studio.stamp")
  else()
    file(WRITE "${_mj}/lib/mujoco_studio.stamp" "${STAMP}")
  endif()
  execute_process(
    COMMAND ${CMAKE_COMMAND} -S "${_root}/fixture" -B "${_root}/${NAME}"
      -DMUJOCO_DIR=${_mj} -DWITH_STUDIO=ON -DMJR_STUDIO_SOURCE_DIR=${_src} ${ARGN}
    RESULT_VARIABLE _rc OUTPUT_VARIABLE _out ERROR_VARIABLE _err)
  if(EXPECT_ERR STREQUAL "")
    if(NOT _rc EQUAL 0)
      message(FATAL_ERROR "${NAME}: configure failed\n${_out}${_err}")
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

run_case(missing NONE "has[ \n]+no[ \n]+stamp")
run_case(wrong_pin "pin=0.0.0\nsource_hash=${_hash}\n" "stamp[ \n]+pin")
run_case(wrong_hash "pin=4.0.1\nsource_hash=deadbeef\n" "source_hash")
run_case(match "pin=4.0.1\nsource_hash=${_hash}\n" "")

# Editing the vendored tree after install must invalidate the stamp.
file(APPEND "${_src}/b.cc" "changed\n")
run_case(tree_changed "pin=4.0.1\nsource_hash=${_hash}\n" "source_hash")

# A package that does not stage the library must verify the hash too.
file(APPEND "${_src}/b.cc" "more\n")
run_case(consumer_wrong_hash "pin=4.0.1\nsource_hash=deadbeef\n" "source_hash" -DMJR_STAGE_STUDIO_LIBRARY=OFF)
run_case(consumer_missing_hash "pin=4.0.1\n" "source_hash" -DMJR_STAGE_STUDIO_LIBRARY=OFF)
execute_process(
  COMMAND bash -c "find . -type f ! -name 'README*' ! -name install_studio_library.sh ! -path './build/*' | LC_ALL=C sort | xargs sha256sum | sha256sum | cut -d' ' -f1"
  WORKING_DIRECTORY "${_src}" OUTPUT_VARIABLE _hash2 OUTPUT_STRIP_TRAILING_WHITESPACE)
run_case(consumer_match "pin=4.0.1\nsource_hash=${_hash2}\n" "" -DMJR_STAGE_STUDIO_LIBRARY=OFF)
