# mujoco_nexus is the only package that installs libmujoco_studio.so and its assets, and the nexus libraries that link
# Studio resolve the staged copy through their own RUNPATH, with LD_LIBRARY_PATH unset. Only the Studio dependency is
# checked: libmujoco itself is staged by both mujoco_ros and mujoco_nexus (ConfigureStudio) and is not checked here.
# Assumes isolated install prefixes; under --merge-install NEXUS_LIB_DIR and ROS_LIB_DIR are the same directory.
# usage: cmake -DNEXUS_LIB_DIR=<mujoco_nexus lib dir> -DROS_LIB_DIR=<mujoco_ros lib dir> -P nexus_stages_studio_test.cmake
foreach(_var NEXUS_LIB_DIR ROS_LIB_DIR)
  if(NOT ${_var})
    message(FATAL_ERROR "${_var} is required")
  endif()
endforeach()

if(NOT EXISTS "${NEXUS_LIB_DIR}/libmujoco_studio.so")
  message(FATAL_ERROR "mujoco_nexus did not stage libmujoco_studio.so into ${NEXUS_LIB_DIR}")
endif()
if(NOT IS_DIRECTORY "${NEXUS_LIB_DIR}/assets")
  message(FATAL_ERROR "mujoco_nexus did not stage the Studio assets next to libmujoco_studio.so in ${NEXUS_LIB_DIR}")
endif()
if(EXISTS "${ROS_LIB_DIR}/libmujoco_studio.so")
  message(FATAL_ERROR
    "${ROS_LIB_DIR}/libmujoco_studio.so exists: mujoco_ros stages Studio too, or an earlier build left a stale copy "
    "that can shadow the nexus one (rebuild mujoco_ros with --clean)")
endif()

find_program(_readelf readelf REQUIRED)
find_program(_ldd ldd REQUIRED)
file(GLOB _nexus_libs LIST_DIRECTORIES false "${NEXUS_LIB_DIR}/libmujoco_nexus*.so")
set(_hosts "")
foreach(_lib IN LISTS _nexus_libs)
  execute_process(COMMAND "${_readelf}" -d "${_lib}" OUTPUT_VARIABLE _dyn RESULT_VARIABLE _rc)
  if(NOT _rc EQUAL 0)
    message(FATAL_ERROR "readelf failed on ${_lib}")
  endif()
  if(_dyn MATCHES "NEEDED[^\n]*\\[libmujoco_studio\\.so\\]")
    list(APPEND _hosts "${_lib}")
  endif()
endforeach()
if(NOT _hosts)
  message(FATAL_ERROR "no mujoco_nexus library in ${NEXUS_LIB_DIR} links libmujoco_studio.so: ${_nexus_libs}")
endif()

file(REAL_PATH "${NEXUS_LIB_DIR}/libmujoco_studio.so" _staged)
foreach(_host IN LISTS _hosts)
  execute_process(
    COMMAND "${CMAKE_COMMAND}" -E env --unset=LD_LIBRARY_PATH "${_ldd}" "${_host}"
    OUTPUT_VARIABLE _ldd_out ERROR_VARIABLE _ldd_err RESULT_VARIABLE _rc)
  if(NOT _ldd_out MATCHES "libmujoco_studio\\.so => ([^ \n]+)")
    message(FATAL_ERROR "ldd did not resolve libmujoco_studio.so for ${_host} (${_rc}):\n${_ldd_out}${_ldd_err}")
  endif()
  file(REAL_PATH "${CMAKE_MATCH_1}" _resolved)
  if(NOT _resolved STREQUAL _staged)
    message(FATAL_ERROR "${_host} loads ${CMAKE_MATCH_1}, not the staged ${NEXUS_LIB_DIR}/libmujoco_studio.so")
  endif()
endforeach()
message(STATUS "Studio staged only by mujoco_nexus; libmujoco_studio.so resolved from ${NEXUS_LIB_DIR} by: ${_hosts}")
