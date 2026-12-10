cmake_minimum_required(VERSION 3.16 FATAL_ERROR)
project(mujoco_nexus VERSION 2.2.0 LANGUAGES CXX)

if(DEFINED ENV{ROS_VERSION})
  set(ROS_VERSION $ENV{ROS_VERSION})
else()
  message(FATAL_ERROR "ROS_VERSION is not defined")
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

list(APPEND CMAKE_MODULE_PATH "${PROJECT_SOURCE_DIR}/cmake")

if(ROS_VERSION EQUAL 1)
  find_package(catkin REQUIRED COMPONENTS roslib)
else()
  find_package(ament_cmake REQUIRED)
  find_package(ament_index_cpp REQUIRED)
endif()
find_package(mujoco 4.0.1 REQUIRED)
find_package(tinyxml2 REQUIRED)

set(MJR_NEXUS_WARNINGS
  -Wall
  -Wextra
  -Wpedantic
  -Wnon-virtual-dtor
  -Wold-style-cast
  -Wcast-align
  -Woverloaded-virtual
  -Wformat=2
  -Wno-missing-field-initializers
  -Wno-int-in-bool-context
  -Wno-sign-compare
  -Wno-unknown-pragmas
  -Werror
)

if(ROS_VERSION EQUAL 1)
  # roslib stays private: consumers never see it, so plain CMake consumers can load this config.
  catkin_package(
    INCLUDE_DIRS include
    LIBRARIES ${PROJECT_NAME}
    DEPENDS mujoco
    CFG_EXTRAS mujoco_nexus-extras
  )
endif()

add_library(${PROJECT_NAME} SHARED
  src/middleware/middleware_core.cpp
  src/middleware/model_edit_batch.cpp
  src/middleware/plugin_host.cpp
  src/middleware/sim_time_policy.cpp
  src/core_log.cpp
  src/runtime_options.cpp
  src/extended_params.cpp
  src/description_text_inject.cpp
  src/description_converter.cpp
  src/description_bundle.cpp
  src/mesh_uri_prep.cpp
  src/glb_visual_prep.cpp
  src/ascii_stl_convert.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_include_directories(${PROJECT_NAME} SYSTEM PRIVATE ${PROJECT_SOURCE_DIR}/third_party/cgltf)
# Extended Params public structs hold tinyxml2 documents and elements.
target_link_libraries(${PROJECT_NAME} PUBLIC mujoco::mujoco tinyxml2::tinyxml2)
target_compile_options(${PROJECT_NAME} PRIVATE ${MJR_NEXUS_WARNINGS})
# Selects the package index that resolves package:// URIs.
target_compile_definitions(${PROJECT_NAME} PRIVATE ROS_1=1 ROS_2=2 MJR_ROS_VERSION=${ROS_VERSION})
if(ROS_VERSION EQUAL 1)
  target_include_directories(${PROJECT_NAME} SYSTEM PRIVATE ${catkin_INCLUDE_DIRS})
  target_link_libraries(${PROJECT_NAME} PRIVATE ${catkin_LIBRARIES})
else()
  target_link_libraries(${PROJECT_NAME} PRIVATE ament_index_cpp::ament_index_cpp)
endif()

if(ROS_VERSION EQUAL 1)
  install(TARGETS ${PROJECT_NAME}
    LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
    ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  )
  install(DIRECTORY include/ DESTINATION ${CATKIN_GLOBAL_INCLUDE_DESTINATION})
  install(DIRECTORY assets DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})

  if(CATKIN_ENABLE_TESTING)
    add_subdirectory(test)
  endif()
else()
  install(TARGETS ${PROJECT_NAME}
    EXPORT export_${PROJECT_NAME}
    LIBRARY DESTINATION lib
    ARCHIVE DESTINATION lib
    RUNTIME DESTINATION bin
  )
  install(DIRECTORY include/ DESTINATION include)
  install(DIRECTORY assets DESTINATION share/${PROJECT_NAME})

  if(BUILD_TESTING)
    add_subdirectory(test)
  endif()

  configure_file(
    cmake/mujoco_nexus-extras.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/mujoco_nexus-extras.cmake
    @ONLY
  )
  ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
  ament_package(CONFIG_EXTRAS ${CMAKE_CURRENT_BINARY_DIR}/mujoco_nexus-extras.cmake)
endif()
