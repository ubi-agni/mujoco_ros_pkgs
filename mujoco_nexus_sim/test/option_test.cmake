# Configures mujoco_nexus_sim twice and checks that the plain mujoco_server target exists only with
# BUILD_MIDDLEWARE_FREE=ON, and that the option defaults to OFF.
# usage: cmake -DSOURCE_DIR=<mujoco_nexus_sim> -DWORK_DIR=<scratch> -DCMAKE_PREFIX_PATH=<paths> -P option_test.cmake

function(configure_and_list_targets name option out_targets out_cache)
  set(build "${WORK_DIR}/${name}")
  file(REMOVE_RECURSE "${build}")
  execute_process(
    COMMAND ${CMAKE_COMMAND} -S "${SOURCE_DIR}" -B "${build}" ${option}
      -DCMAKE_PREFIX_PATH=${CMAKE_PREFIX_PATH} -DBUILD_TESTING=OFF
    RESULT_VARIABLE result OUTPUT_VARIABLE log ERROR_VARIABLE log)
  if(NOT result EQUAL 0)
    message(FATAL_ERROR "configure '${name}' failed:\n${log}")
  endif()
  execute_process(
    COMMAND ${CMAKE_COMMAND} --build "${build}" --target help
    OUTPUT_VARIABLE targets RESULT_VARIABLE result)
  if(NOT result EQUAL 0)
    message(FATAL_ERROR "target listing '${name}' failed")
  endif()
  file(STRINGS "${build}/CMakeCache.txt" cache REGEX "^BUILD_MIDDLEWARE_FREE:")
  set(${out_targets} "${targets}" PARENT_SCOPE)
  set(${out_cache} "${cache}" PARENT_SCOPE)
endfunction()

configure_and_list_targets(default "" default_targets default_cache)
if(NOT default_cache MATCHES "=OFF$")
  message(FATAL_ERROR "BUILD_MIDDLEWARE_FREE must default to OFF, got '${default_cache}'")
endif()
if(default_targets MATCHES "mujoco_server")
  message(FATAL_ERROR "mujoco_server must not be a target by default:\n${default_targets}")
endif()

configure_and_list_targets(on "-DBUILD_MIDDLEWARE_FREE=ON" on_targets on_cache)
if(NOT on_targets MATCHES "mujoco_server")
  message(FATAL_ERROR "BUILD_MIDDLEWARE_FREE=ON must define mujoco_server:\n${on_targets}")
endif()
