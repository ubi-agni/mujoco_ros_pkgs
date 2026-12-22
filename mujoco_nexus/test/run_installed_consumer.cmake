foreach(_var NEXUS_CONFIG_DIR EXPECTED_MUJOCO_DIR CONSUMER_SOURCE_DIR CONSUMER_BINARY_DIR)
  if(NOT DEFINED ${_var} OR "${${_var}}" STREQUAL "")
    message(FATAL_ERROR "installed consumer test requires ${_var}")
  endif()
endforeach()
if(NOT EXISTS "${NEXUS_CONFIG_DIR}/mujoco_nexusConfig.cmake")
  message(FATAL_ERROR "no installed mujoco_nexus config under '${NEXUS_CONFIG_DIR}'")
endif()

# A fresh tree keeps cached find results from hiding a broken fallback.
file(REMOVE_RECURSE "${CONSUMER_BINARY_DIR}")

# Without prefix paths, mujoco::mujoco can only come from the config's baked-in MuJoCo root.
execute_process(
  COMMAND ${CMAKE_COMMAND} -E env --unset=CMAKE_PREFIX_PATH --unset=AMENT_PREFIX_PATH
          ${CMAKE_COMMAND}
            -S "${CONSUMER_SOURCE_DIR}"
            -B "${CONSUMER_BINARY_DIR}"
            "-Dmujoco_nexus_DIR=${NEXUS_CONFIG_DIR}"
            "-DEXPECTED_MUJOCO_DIR=${EXPECTED_MUJOCO_DIR}"
  RESULT_VARIABLE _configure_result
)
if(NOT _configure_result EQUAL 0)
  message(FATAL_ERROR "installed consumer configure failed (${_configure_result})")
endif()

execute_process(
  COMMAND ${CMAKE_COMMAND} --build "${CONSUMER_BINARY_DIR}"
  RESULT_VARIABLE _build_result
)
if(NOT _build_result EQUAL 0)
  message(FATAL_ERROR "installed consumer build failed (${_build_result})")
endif()
