# Studio is always required: opting out with WITH_STUDIO (OFF or anything but ON) stops the
# configure, with or without Python bindings, and a MUJOCO_DIR without the pinned libmujoco stops
# it too.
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

function(expect_fail NAME PATTERN)
  execute_process(
    COMMAND ${CMAKE_COMMAND} -E env --unset=MUJOCO_DIR ${CMAKE_COMMAND}
      -S "${_root}/fixture" -B "${_root}/${NAME}" -DMUJOCO_DIR=${_root}/empty_mujoco ${ARGN}
    RESULT_VARIABLE _rc
    OUTPUT_VARIABLE _out
    ERROR_VARIABLE _err
  )
  if(_rc EQUAL 0)
    message(FATAL_ERROR "${NAME}: configure succeeded; it must fail\n${_out}${_err}")
  endif()
  if(NOT _err MATCHES "${PATTERN}")
    message(FATAL_ERROR "${NAME}: failed for another reason (wanted '${PATTERN}')\n${_out}${_err}")
  endif()
endfunction()

expect_fail(bindings_studio_off "WITH_STUDIO=OFF" -DBUILD_PYTHON_BINDINGS=ON -DWITH_STUDIO=OFF)
expect_fail(no_bindings_studio_off "WITH_STUDIO=OFF" -DBUILD_PYTHON_BINDINGS=OFF -DWITH_STUDIO=OFF)
expect_fail(bindings_unset_studio_off "WITH_STUDIO=OFF" -DWITH_STUDIO=OFF)
expect_fail(studio_auto "WITH_STUDIO=AUTO" -DWITH_STUDIO=AUTO)

# Without Python bindings the MuJoCo release is still checked.
expect_fail(no_bindings_no_libmujoco "libmujoco\\.so\\.4\\.1\\.0" -DBUILD_PYTHON_BINDINGS=OFF)
expect_fail(studio_on_no_libmujoco "libmujoco\\.so\\.4\\.1\\.0" -DWITH_STUDIO=ON)
