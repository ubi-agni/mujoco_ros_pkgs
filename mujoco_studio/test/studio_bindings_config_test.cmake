# The Python bindings run on the Studio host: asking for them without Studio must stop the configure.
# usage: cmake -DOUT_DIR=<scratch dir> -P studio_bindings_config_test.cmake
if(NOT OUT_DIR)
  message(FATAL_ERROR "OUT_DIR is required")
endif()
set(_root "${OUT_DIR}/studio_bindings_config_test")
file(REMOVE_RECURSE "${_root}")
file(MAKE_DIRECTORY "${_root}/fixture" "${_root}/empty_mujoco")

file(WRITE "${_root}/fixture/CMakeLists.txt" "
cmake_minimum_required(VERSION 3.16)
project(studio_bindings_config_test LANGUAGES NONE)
list(APPEND CMAKE_MODULE_PATH \"${CMAKE_CURRENT_LIST_DIR}/../cmake\")
include(ConfigureStudio)
")

function(run_case NAME EXPECT_OK)
  execute_process(
    COMMAND ${CMAKE_COMMAND} -S "${_root}/fixture" -B "${_root}/${NAME}"
      -DMUJOCO_DIR=${_root}/empty_mujoco ${ARGN}
    RESULT_VARIABLE _rc
    OUTPUT_VARIABLE _out
    ERROR_VARIABLE _err
  )
  if(EXPECT_OK AND NOT _rc EQUAL 0)
    message(FATAL_ERROR "${NAME}: configure failed\n${_out}${_err}")
  elseif(NOT EXPECT_OK)
    if(_rc EQUAL 0)
      message(FATAL_ERROR "${NAME}: configure succeeded; Python bindings without Studio must fail\n${_out}${_err}")
    endif()
    if(NOT _err MATCHES "Python bindings need the MuJoCo Studio host")
      message(FATAL_ERROR "${NAME}: failed for another reason\n${_out}${_err}")
    endif()
  endif()
endfunction()

run_case(bindings_studio_off FALSE -DBUILD_PYTHON_BINDINGS=ON -DWITH_STUDIO=OFF)
run_case(bindings_studio_auto_missing FALSE -DBUILD_PYTHON_BINDINGS=ON -DWITH_STUDIO=AUTO)
run_case(no_bindings_studio_off TRUE -DBUILD_PYTHON_BINDINGS=OFF -DWITH_STUDIO=OFF)
run_case(bindings_unset_studio_off TRUE -DWITH_STUDIO=OFF)
