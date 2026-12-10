# OffscreenHost still lives in mujoco_ros: the open fix/per-camera-offscreen-resolution branch edits it, so it
# moves to this package together with the namespace rename. Until then it compiles here from the sibling tree and
# its header is installed from this package only.
set(_mjr_offscreen_host_dir "${PROJECT_SOURCE_DIR}/../mujoco_ros")
if(NOT EXISTS "${_mjr_offscreen_host_dir}/src/rendering/offscreen_host.cpp"
    OR NOT EXISTS "${_mjr_offscreen_host_dir}/include/mujoco_ros/rendering/offscreen_host.hpp")
  message(FATAL_ERROR
    "mujoco_ros_render_core compiles OffscreenHost from the sibling mujoco_ros source tree, which is missing at "
    "${_mjr_offscreen_host_dir}")
endif()
set(_mjr_offscreen_host_include "${CMAKE_CURRENT_BINARY_DIR}/offscreen_host_include")
configure_file(
  "${_mjr_offscreen_host_dir}/include/mujoco_ros/rendering/offscreen_host.hpp"
  "${_mjr_offscreen_host_include}/mujoco_ros/rendering/offscreen_host.hpp"
  COPYONLY
)

add_library(mujoco_ros_render_core SHARED
  ${CMAKE_CURRENT_LIST_DIR}/../src/rendering/render_demand.cpp
  ${CMAKE_CURRENT_LIST_DIR}/../src/rendering/frame_boundary.cpp
  ${CMAKE_CURRENT_LIST_DIR}/../src/rendering/render_backend.cpp
  ${CMAKE_CURRENT_LIST_DIR}/../src/rendering/render_core.cpp
  ${CMAKE_CURRENT_LIST_DIR}/../src/rendering/render_snapshot.cpp
  ${_mjr_offscreen_host_dir}/src/rendering/offscreen_host.cpp
)

target_include_directories(mujoco_ros_render_core
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_LIST_DIR}/../include>
    $<BUILD_INTERFACE:${_mjr_offscreen_host_include}>
    $<INSTALL_INTERFACE:include>
)
# Public headers use the GenerationId types the Middleware Core defines.
target_link_libraries(mujoco_ros_render_core PUBLIC mujoco::mujoco mujoco_nexus)
# The mjrf offscreen backend renders through the Studio library's Filament scene builder, which
# declares std::span in its headers. Consumers of the public headers stay on C++17.
target_link_libraries(mujoco_ros_render_core PRIVATE mujoco::studio)
target_compile_features(mujoco_ros_render_core PUBLIC cxx_std_17)
target_compile_features(mujoco_ros_render_core PRIVATE cxx_std_20)
# Resolves the libmujoco_studio.so this package stages next to it.
set_target_properties(mujoco_ros_render_core PROPERTIES INSTALL_RPATH "$ORIGIN")
get_target_property(_mjr_render_core_type mujoco_ros_render_core TYPE)
if(NOT _mjr_render_core_type STREQUAL "SHARED_LIBRARY")
  message(FATAL_ERROR
    "mujoco_ros_render_core must be SHARED (got ${_mjr_render_core_type})")
endif()
if(BUILD_TESTING OR CATKIN_ENABLE_TESTING)
  target_compile_definitions(mujoco_ros_render_core PUBLIC MJR_BUILD_TESTING=1)
endif()

if(_MUJOCO_RESOLVED_OFFSCREEN_BACKEND STREQUAL "GLFW")
  # glfw_library.cpp and glfw_dispatch.cc hold process-wide statics; compile into
  # exactly one library. render_core owns both when offscreen is GLFW (GUI is ON).
  target_sources(mujoco_ros_render_core PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}/../src/rendering/glfw_library.cpp
    ${CMAKE_CURRENT_LIST_DIR}/../src/glfw_dispatch.cc)
  set_property(TARGET mujoco_ros_render_core PROPERTY POSITION_INDEPENDENT_CODE ON)
  target_compile_definitions(mujoco_ros_render_core PRIVATE MJR_RENDER_BACKEND_GLFW=1)
  target_link_libraries(mujoco_ros_render_core PRIVATE ${GLFW})
elseif(_MUJOCO_RESOLVED_OFFSCREEN_BACKEND STREQUAL "EGL")
  target_compile_definitions(mujoco_ros_render_core PRIVATE MJR_RENDER_BACKEND_EGL=1)
elseif(_MUJOCO_RESOLVED_OFFSCREEN_BACKEND STREQUAL "OSMESA")
  target_compile_definitions(mujoco_ros_render_core PRIVATE MJR_RENDER_BACKEND_OSMESA=1)
endif()

if(_MUJOCO_RESOLVED_OFFSCREEN_BACKEND STREQUAL "EGL" AND TARGET OpenGL::EGL)
  target_link_libraries(mujoco_ros_render_core PRIVATE OpenGL::EGL)
elseif(_MUJOCO_RESOLVED_OFFSCREEN_BACKEND STREQUAL "OSMESA" AND TARGET OSMesa::OSMesa)
  target_link_libraries(mujoco_ros_render_core PRIVATE OSMesa::OSMesa)
endif()

if(PROJECT_NAME STREQUAL "mujoco_nexus")
  if(ROS_VERSION EQUAL "1")
    install(TARGETS mujoco_ros_render_core
      EXPORT mujoco_ros_render_coreTargets
      LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
      RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
      ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
    )
    install(FILES "${_mjr_offscreen_host_include}/mujoco_ros/rendering/offscreen_host.hpp"
      DESTINATION ${CATKIN_GLOBAL_INCLUDE_DESTINATION}/mujoco_ros/rendering
    )
  else()
    install(TARGETS mujoco_ros_render_core
      EXPORT export_${PROJECT_NAME}
      LIBRARY DESTINATION lib
      RUNTIME DESTINATION lib
      ARCHIVE DESTINATION lib
    )
    install(TARGETS mujoco_ros_render_core
      EXPORT mujoco_ros_render_coreTargets
      LIBRARY DESTINATION lib
      RUNTIME DESTINATION lib
      ARCHIVE DESTINATION lib
    )
    install(FILES "${_mjr_offscreen_host_include}/mujoco_ros/rendering/offscreen_host.hpp"
      DESTINATION include/mujoco_ros/rendering
    )
  endif()

  include(CMakePackageConfigHelpers)
  set(render_core_package_dir "lib/cmake/mujoco_ros_render_core")
  configure_package_config_file(
    ${CMAKE_CURRENT_LIST_DIR}/mujoco_ros_render_coreConfig.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/mujoco_ros_render_coreConfig.cmake
    INSTALL_DESTINATION ${render_core_package_dir}
  )
  write_basic_package_version_file(
    ${CMAKE_CURRENT_BINARY_DIR}/mujoco_ros_render_coreConfigVersion.cmake
    VERSION ${PROJECT_VERSION}
    COMPATIBILITY SameMajorVersion
  )
  install(EXPORT mujoco_ros_render_coreTargets
    FILE mujoco_ros_render_coreTargets.cmake
    NAMESPACE mujoco_ros::
    DESTINATION ${render_core_package_dir}
  )
  install(FILES
    ${CMAKE_CURRENT_BINARY_DIR}/mujoco_ros_render_coreConfig.cmake
    ${CMAKE_CURRENT_BINARY_DIR}/mujoco_ros_render_coreConfigVersion.cmake
    ${CMAKE_CURRENT_LIST_DIR}/../cmake/Findmujoco.cmake
    DESTINATION ${render_core_package_dir}
  )
  if(_MUJOCO_RESOLVED_OFFSCREEN_BACKEND STREQUAL "OSMESA")
    install(FILES ${CMAKE_CURRENT_LIST_DIR}/../cmake/FindOSMesa.cmake
      DESTINATION ${render_core_package_dir}
    )
  endif()
endif()
