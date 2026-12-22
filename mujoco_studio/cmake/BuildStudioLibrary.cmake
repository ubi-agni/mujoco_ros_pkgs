include_guard()

# Reads a setting from a CMake variable first and the environment second.
function(_mjr_studio_setting OUT NAME)
  if(DEFINED ${NAME})
    set(${OUT} "${${NAME}}" PARENT_SCOPE)
  elseif(DEFINED ENV{${NAME}})
    set(${OUT} "$ENV{${NAME}}" PARENT_SCOPE)
  else()
    set(${OUT} "" PARENT_SCOPE)
  endif()
endfunction()

# Runs one child CMake step and stops the configure with the tail of its output when it fails.
# The output is echoed live because a cold Filament build takes a long time.
function(_mjr_studio_run STEP)
  set(_echo "")
  if(CMAKE_VERSION VERSION_GREATER_EQUAL 3.18)
    set(_echo ECHO_OUTPUT_VARIABLE ECHO_ERROR_VARIABLE)
  endif()
  execute_process(COMMAND ${ARGN}
    RESULT_VARIABLE _rc OUTPUT_VARIABLE _out ERROR_VARIABLE _err ${_echo})
  if(NOT _rc EQUAL 0)
    set(_log "${_out}\n${_err}")
    string(LENGTH "${_log}" _len)
    if(_len GREATER 4000)
      math(EXPR _from "${_len} - 4000")
      string(SUBSTRING "${_log}" ${_from} -1 _log)
    endif()
    message(FATAL_ERROR "Studio library ${STEP} failed (exit ${_rc}). Last output:\n${_log}")
  endif()
endfunction()

# Builds libmujoco_studio.so from <source_dir> and installs it into <mujoco_dir> together with its
# headers and assets, then writes the stamp that ConfigureStudio checks. A failed step stops the
# configure before any stamp exists, so a half-installed library is never trusted.
#
# Settings (CMake variable or environment variable):
#   MJR_STUDIO_BUILD_DIR   child build tree, default <build>/mujoco_studio_build
#   MJR_STUDIO_DEPS_DIR    the _deps directory of an earlier Studio build; each <name>-src tree
#                          replaces its download. FetchContent skips the patch commands and the
#                          custom CMakeLists copy for such a tree, so it must already be patched
#                          and populated by that earlier build. MUJOCO_CMAKE_DEP_CACHE tarballs
#                          are patched like a download.
#   FETCHCONTENT_BASE_DIR, MUJOCO_CMAKE_DEP_CACHE, FETCHCONTENT_FULLY_DISCONNECTED
#                          passed to the child unchanged
function(mjr_build_studio_library MUJOCO_PREFIX SOURCE_DIR PIN HASH)
  # Fail before compiling anything if the install target cannot take the result.
  foreach(_dir lib include/mujoco)
    set(_probe "${MUJOCO_PREFIX}/${_dir}/.mjr_write_probe")
    execute_process(COMMAND ${CMAKE_COMMAND} -E touch "${_probe}"
      RESULT_VARIABLE _rc OUTPUT_QUIET ERROR_QUIET)
    if(NOT _rc EQUAL 0)
      message(FATAL_ERROR
        "The Studio library must be (re)built into MUJOCO_DIR='${MUJOCO_PREFIX}', but "
        "${MUJOCO_PREFIX}/${_dir} is not writable. Make MUJOCO_DIR writable, or install a "
        "matching libmujoco_studio.so and mujoco_studio.stamp there.")
    endif()
    file(REMOVE "${_probe}")
  endforeach()

  _mjr_studio_setting(_build_dir MJR_STUDIO_BUILD_DIR)
  if(_build_dir STREQUAL "")
    set(_build_dir "${CMAKE_BINARY_DIR}/mujoco_studio_build")
  endif()

  set(_args -DCMAKE_BUILD_TYPE=Release "-DMUJOCO_DIR=${MUJOCO_PREFIX}")
  # A build tree keeps the generator it was created with; naming another one would be an error.
  if(NOT EXISTS "${_build_dir}/CMakeCache.txt")
    find_program(_mjr_ninja ninja)
    if(_mjr_ninja)
      list(APPEND _args -G Ninja)
    endif()
  endif()
  find_program(_mjr_ccache ccache)
  if(_mjr_ccache)
    list(APPEND _args -DCMAKE_C_COMPILER_LAUNCHER=ccache -DCMAKE_CXX_COMPILER_LAUNCHER=ccache)
  endif()

  foreach(_name FETCHCONTENT_BASE_DIR MUJOCO_CMAKE_DEP_CACHE FETCHCONTENT_FULLY_DISCONNECTED)
    _mjr_studio_setting(_value ${_name})
    if(NOT _value STREQUAL "")
      list(APPEND _args "-D${_name}=${_value}")
    endif()
  endforeach()

  _mjr_studio_setting(_deps_dir MJR_STUDIO_DEPS_DIR)
  if(NOT _deps_dir STREQUAL "")
    if(NOT IS_DIRECTORY "${_deps_dir}")
      message(FATAL_ERROR "MJR_STUDIO_DEPS_DIR='${_deps_dir}' is not a directory.")
    endif()
    file(GLOB _trees LIST_DIRECTORIES true "${_deps_dir}/*-src")
    foreach(_tree IN LISTS _trees)
      if(IS_DIRECTORY "${_tree}")
        get_filename_component(_name "${_tree}" NAME)
        string(REGEX REPLACE "-src$" "" _name "${_name}")
        string(TOUPPER "${_name}" _name)
        list(APPEND _args "-DFETCHCONTENT_SOURCE_DIR_${_name}=${_tree}")
        message(STATUS "Studio dependency ${_name} comes from ${_tree}")
      endif()
    endforeach()
  endif()

  message(STATUS "Building the MuJoCo Studio library into ${MUJOCO_PREFIX} (build tree ${_build_dir})")
  file(REMOVE "${MUJOCO_PREFIX}/lib/mujoco_studio.stamp")
  cmake_host_system_information(RESULT _jobs QUERY NUMBER_OF_LOGICAL_CORES)
  _mjr_studio_run("configure"
    ${CMAKE_COMMAND} -S "${SOURCE_DIR}" -B "${_build_dir}" ${_args})
  _mjr_studio_run("build"
    ${CMAKE_COMMAND} --build "${_build_dir}" --target mujoco_studio_library --parallel ${_jobs})
  _mjr_studio_run("install"
    ${CMAKE_COMMAND} --install "${_build_dir}" --component studio_library --prefix "${MUJOCO_PREFIX}")
  file(WRITE "${MUJOCO_PREFIX}/lib/mujoco_studio.stamp" "pin=${PIN}\nsource_hash=${HASH}\n")
endfunction()
