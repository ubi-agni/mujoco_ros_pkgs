if(ROS_VERSION EQUAL 2)
  find_package(ament_cmake_gtest REQUIRED)
endif()

# Robot fixtures are shared with the mujoco_ros suites.
set(MJR_NEXUS_TEST_RESOURCES_DIR "${PROJECT_SOURCE_DIR}/../mujoco_ros/test/resources")

function(add_mujoco_nexus_test TEST_NAME)
  cmake_parse_arguments(NT "" "" "SOURCES;DEFINITIONS" ${ARGN})
  if(ROS_VERSION EQUAL 1)
    catkin_add_gtest(${TEST_NAME} ${NT_SOURCES})
    target_link_libraries(${TEST_NAME} gtest_main)
  else()
    ament_add_gtest(${TEST_NAME} ${NT_SOURCES})
  endif()
  target_include_directories(${TEST_NAME} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/middleware)
  target_compile_definitions(${TEST_NAME} PRIVATE
    TEST_RESOURCES_DIR="${MJR_NEXUS_TEST_RESOURCES_DIR}"
    ${NT_DEFINITIONS}
  )
  target_compile_options(${TEST_NAME} PRIVATE ${MJR_NEXUS_WARNINGS})
  target_link_libraries(${TEST_NAME} ${PROJECT_NAME})
endfunction()

add_mujoco_nexus_test(description_converter_test SOURCES description/description_converter_test.cpp)
add_mujoco_nexus_test(description_converter_integration_test
  SOURCES description/description_converter_test.cpp
  DEFINITIONS DESCRIPTION_CONVERTER_INTEGRATION_TESTS
)
add_mujoco_nexus_test(description_text_inject_test SOURCES description/description_text_inject_test.cpp)
add_mujoco_nexus_test(description_bundle_test SOURCES description/description_bundle_test.cpp)
add_mujoco_nexus_test(extended_params_test SOURCES description/extended_params_test.cpp)
add_mujoco_nexus_test(mesh_uri_prep_test SOURCES description/mesh_uri_prep_test.cpp)
add_mujoco_nexus_test(glb_visual_prep_test SOURCES description/glb_visual_prep_test.cpp)
add_mujoco_nexus_test(ascii_stl_convert_test SOURCES description/ascii_stl_convert_test.cpp)

add_mujoco_nexus_test(core_log_test SOURCES core_log_test.cpp)
# Drives the private stream macros the converter logs through.
target_include_directories(core_log_test PRIVATE ${PROJECT_SOURCE_DIR}/src)

add_mujoco_nexus_test(runtime_options_test SOURCES middleware/runtime_options_test.cpp)
add_mujoco_nexus_test(plugin_host_test SOURCES middleware/plugin_host_test.cpp)
add_mujoco_nexus_test(middleware_core_test SOURCES middleware/middleware_core_test.cpp)
add_mujoco_nexus_test(model_edit_batch_test SOURCES middleware/model_edit_batch_test.cpp)
add_mujoco_nexus_test(sim_time_policy_test SOURCES middleware/sim_time_policy_test.cpp)

if(ROS_VERSION EQUAL 2)
  add_test(NAME installed_consumer_mujoco_fallback
    COMMAND ${CMAKE_COMMAND}
      "-DNEXUS_CONFIG_DIR=${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/cmake"
      "-DEXPECTED_MUJOCO_DIR=${MUJOCO_DIR}"
      "-DCONSUMER_SOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR}/installed_consumer"
      "-DCONSUMER_BINARY_DIR=${CMAKE_CURRENT_BINARY_DIR}/installed_consumer"
      -P ${CMAKE_CURRENT_SOURCE_DIR}/run_installed_consumer.cmake
  )
  set_tests_properties(installed_consumer_mujoco_fallback PROPERTIES TIMEOUT 120)
endif()
