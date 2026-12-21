find_package(GTest REQUIRED)
set(MJR_NEXUS_TEST_RESULTS_DIR "${CMAKE_BINARY_DIR}/test_results/${PROJECT_NAME}")
file(MAKE_DIRECTORY "${MJR_NEXUS_TEST_RESULTS_DIR}")

# Robot fixtures are shared with the mujoco_ros suites.
set(MJR_NEXUS_TEST_RESOURCES_DIR "${PROJECT_SOURCE_DIR}/../mujoco_ros/test/resources")

function(add_mujoco_nexus_test TEST_NAME)
  cmake_parse_arguments(NT "" "" "SOURCES;DEFINITIONS" ${ARGN})
  add_executable(${TEST_NAME} ${NT_SOURCES})
  target_link_libraries(${TEST_NAME} GTest::gtest_main)
  add_test(NAME ${TEST_NAME}
    COMMAND ${TEST_NAME} --gtest_output=xml:${MJR_NEXUS_TEST_RESULTS_DIR}/${TEST_NAME}.gtest.xml)
  set_tests_properties(${TEST_NAME} PROPERTIES TIMEOUT 60)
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
add_mujoco_nexus_test(collision_override_test SOURCES middleware/collision_override_test.cpp)
add_mujoco_nexus_test(middleware_core_test SOURCES middleware/middleware_core_test.cpp)
add_mujoco_nexus_test(model_edit_batch_test SOURCES middleware/model_edit_batch_test.cpp)
add_mujoco_nexus_test(state_edit_plans_test SOURCES middleware/state_edit_plans_test.cpp)
target_include_directories(state_edit_plans_test PRIVATE ${PROJECT_SOURCE_DIR}/src/middleware)
add_mujoco_nexus_test(sim_time_policy_test SOURCES middleware/sim_time_policy_test.cpp)
add_mujoco_nexus_test(share_dir_test SOURCES share_dir_test.cpp)

# The Control API Handle* bodies and the attach/detach gate run without a middleware.
add_mujoco_nexus_test(control_api_service_test SOURCES studio/control_api_service_test.cpp)
add_mujoco_nexus_test(attach_detach_service_test SOURCES studio/attach_detach_service_test.cpp)
target_link_libraries(attach_detach_service_test mujoco_nexus_studio)
add_mujoco_nexus_test(startup_settings_test SOURCES studio/startup_settings_test.cpp)
add_mujoco_nexus_test(reload_world_worker_test SOURCES studio/reload_world_worker_test.cpp)
target_include_directories(reload_world_worker_test PRIVATE ${PROJECT_SOURCE_DIR}/src)
add_mujoco_nexus_test(dropped_model_files_test SOURCES studio/dropped_model_files_test.cpp)
target_include_directories(dropped_model_files_test PRIVATE ${PROJECT_SOURCE_DIR}/src)
add_mujoco_nexus_test(web_stack_test SOURCES studio/web_stack_test.cpp)
target_link_libraries(web_stack_test mujoco_nexus_studio)
target_include_directories(web_stack_test PRIVATE ${PROJECT_SOURCE_DIR}/src)
target_link_libraries(startup_settings_test mujoco_nexus_studio)

# The same Handle* bodies against a live Studio host, embedded without a middleware. Needs an X display.
set(MJR_NEXUS_STUDIO_TEST_HOME "${CMAKE_CURRENT_BINARY_DIR}/studio_home")
file(MAKE_DIRECTORY "${MJR_NEXUS_STUDIO_TEST_HOME}")
add_mujoco_nexus_test(studio_host_harness_test
  SOURCES studio/studio_host_harness_test.cpp
  DEFINITIONS
    TEST_MODEL_FILE="${PROJECT_SOURCE_DIR}/assets/default_world.xml"
    TEST_STUDIO_HOME="${MJR_NEXUS_STUDIO_TEST_HOME}"
)
target_link_libraries(studio_host_harness_test mujoco_nexus_studio_test_support)

add_mujoco_nexus_test(offscreen_host_test SOURCES render/offscreen_host_test.cpp)
target_include_directories(offscreen_host_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/render)
target_link_libraries(offscreen_host_test mujoco_ros_render_core)

# Old mujoco_ros namespace and include root across this package, mujoco_ros and its plugin packages.
add_test(NAME cpp_namespace_audit
  COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/namespace_audit.sh ${PROJECT_SOURCE_DIR}/..
)
set_tests_properties(cpp_namespace_audit PROPERTIES TIMEOUT 60)

add_test(NAME render_backend_config_contract
  COMMAND ${CMAKE_COMMAND}
    -DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}/render_backend_config_test
    -P ${PROJECT_SOURCE_DIR}/cmake/render_backend_config_test.cmake
)
set_tests_properties(render_backend_config_contract PROPERTIES TIMEOUT 30)

add_test(NAME render_core_standalone_installed
  COMMAND ${CMAKE_COMMAND}
    -DBUILD_DIR=${CMAKE_BINARY_DIR}
    -DSTANDALONE_SOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR}/render_core_standalone
    -DSTANDALONE_BINARY_DIR=${CMAKE_CURRENT_BINARY_DIR}/render_core_standalone_build
    -DINSTALL_PREFIX=${CMAKE_INSTALL_PREFIX}
    -DEXPECTED_MUJOCO_DIR=${MUJOCO_DIR}
    "-DMUJOCO_NEXUS_DIR=${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/cmake"
    -P ${CMAKE_CURRENT_SOURCE_DIR}/render_core_standalone/run_installed_smoke.cmake
)
set_tests_properties(render_core_standalone_installed PROPERTIES RUN_SERIAL TRUE)

add_test(NAME installed_consumer_mujoco_fallback
  COMMAND ${CMAKE_COMMAND}
    "-DNEXUS_CONFIG_DIR=${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/cmake"
    "-DEXPECTED_MUJOCO_DIR=${MUJOCO_DIR}"
    "-DCONSUMER_SOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR}/installed_consumer"
    "-DCONSUMER_BINARY_DIR=${CMAKE_CURRENT_BINARY_DIR}/installed_consumer"
    -P ${CMAKE_CURRENT_SOURCE_DIR}/run_installed_consumer.cmake
)
set_tests_properties(installed_consumer_mujoco_fallback PROPERTIES TIMEOUT 120)
