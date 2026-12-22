# The shared binding layer (live views, the host, plugin handles) is compiled into this module from the sources the
# core ships, so the module is built against this flavor's pybind11 and shares no types with any other module.
if(NOT mujoco_nexus_PYTHON_SOURCES)
  message(FATAL_ERROR "mujoco_nexus did not export mujoco_nexus_PYTHON_SOURCES; rebuild and install mujoco_nexus.")
endif()
set(MUJOCO_NEXUS_ROS_SOURCES
  src/module.cpp
  src/studio_host.cpp
  ${mujoco_nexus_PYTHON_SOURCES}
)

if(ROS_VERSION EQUAL "1")
  pybind_add_module(_mujoco_nexus_ros ${MUJOCO_NEXUS_ROS_SOURCES})
else()
  execute_process(
    COMMAND ${Python3_EXECUTABLE} -c "import sysconfig; print(sysconfig.get_config_var('EXT_SUFFIX') or '.so')"
    OUTPUT_VARIABLE PYTHON_EXTENSION_SUFFIX
    OUTPUT_STRIP_TRAILING_WHITESPACE
  )

  add_library(_mujoco_nexus_ros MODULE ${MUJOCO_NEXUS_ROS_SOURCES})
  set_target_properties(_mujoco_nexus_ros PROPERTIES
    PREFIX ""
    SUFFIX "${PYTHON_EXTENSION_SUFFIX}"
  )
endif()

target_include_directories(_mujoco_nexus_ros
  PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
)

if(ROS_VERSION EQUAL "1")
  target_include_directories(_mujoco_nexus_ros SYSTEM PRIVATE ${catkin_INCLUDE_DIRS})
  target_link_libraries(_mujoco_nexus_ros
    PRIVATE
      mujoco_ros_studio
      ${catkin_LIBRARIES}
  )

  install(TARGETS _mujoco_nexus_ros
    LIBRARY DESTINATION ${CATKIN_GLOBAL_PYTHON_DESTINATION}
  )
else()
  target_link_libraries(_mujoco_nexus_ros mujoco_ros_studio pybind11::headers Python3::Python)
  target_include_directories(_mujoco_nexus_ros SYSTEM PRIVATE ${Python3_INCLUDE_DIRS})
  ament_target_dependencies(_mujoco_nexus_ros
    rclcpp
    py_binding_tools
    sensor_msgs
  )

  install(TARGETS _mujoco_nexus_ros
    LIBRARY DESTINATION ${PYTHON_INSTALL_DIR}
    RUNTIME DESTINATION ${PYTHON_INSTALL_DIR}
    ARCHIVE DESTINATION ${PYTHON_INSTALL_DIR}
  )
endif()
