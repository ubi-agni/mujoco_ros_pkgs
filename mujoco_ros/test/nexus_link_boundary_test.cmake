# mujoco_nexus::mujoco_nexus carries the Middleware Core for every flavor, so it must not link a ROS middleware.

if(NOT DEFINED NEXUS_LIBRARY OR "${NEXUS_LIBRARY}" STREQUAL "")
  message(FATAL_ERROR "mujoco_nexus::mujoco_nexus is not available to mujoco_ros (find_package(mujoco_nexus) missing)")
endif()
if(NOT EXISTS "${NEXUS_LIBRARY}")
  message(FATAL_ERROR "mujoco_nexus library does not exist: ${NEXUS_LIBRARY}")
endif()

set(_forbidden_links "rclcpp|roscpp|pluginlib|class_loader|rmw|(^|[/:])(lib)?rcl([:_.]|$)")
foreach(_link IN LISTS NEXUS_INTERFACE_LINKS)
  if(_link MATCHES "${_forbidden_links}")
    message(FATAL_ERROR "mujoco_nexus::mujoco_nexus INTERFACE_LINK_LIBRARIES names a ROS middleware: ${_link}")
  endif()
endforeach()

execute_process(
  COMMAND readelf --dynamic "${NEXUS_LIBRARY}"
  OUTPUT_VARIABLE _dynamic
  ERROR_VARIABLE _dynamic_error
  RESULT_VARIABLE _readelf_result
)
if(NOT _readelf_result EQUAL 0)
  message(FATAL_ERROR "readelf failed on ${NEXUS_LIBRARY}: ${_dynamic_error}")
endif()

string(REGEX MATCHALL "\\(NEEDED\\)[^\n]*\\[[^]\n]+\\]" _needed "${_dynamic}")
set(_links_mujoco FALSE)
foreach(_entry IN LISTS _needed)
  if(_entry MATCHES "\\[lib(rclcpp|roscpp|pluginlib|class_loader|rcl|rmw)[._]")
    message(FATAL_ERROR "mujoco_nexus library links a ROS middleware: ${_entry}")
  endif()
  if(_entry MATCHES "\\[libmujoco\\.so")
    set(_links_mujoco TRUE)
  endif()
endforeach()
# Guards against a readelf format change silently emptying the NEEDED scan.
if(NOT _links_mujoco)
  message(FATAL_ERROR "mujoco_nexus library NEEDED entries do not include libmujoco: ${_needed}")
endif()
