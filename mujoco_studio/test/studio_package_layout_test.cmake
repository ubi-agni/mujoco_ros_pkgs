# mujoco_studio is the only home of the Studio sources and of ConfigureStudio: no second copy under
# mujoco_ros, the owned tree carries its changes without a patch series, the build runs from
# ConfigureStudio and not from a script, the consumers depend on this package, the package stays
# free of ROS client libraries, and the pre-commit hooks check the owned sources.
# usage: cmake -P studio_package_layout_test.cmake
get_filename_component(_package "${CMAKE_CURRENT_LIST_DIR}/.." REALPATH)
get_filename_component(_repo "${_package}/.." ABSOLUTE)

foreach(_required package.xml cmake/ConfigureStudio.cmake cmake/BuildStudioLibrary.cmake
    library/CMakeLists.txt library/LICENSE library/studio/CMakeLists.txt
    library/studio/sim/sim_control.h)
  if(NOT EXISTS "${_package}/${_required}")
    message(FATAL_ERROR "mujoco_studio lacks ${_required}")
  endif()
endforeach()

foreach(_stale mujoco_ros/third_party/mujoco_studio mujoco_ros/cmake/ConfigureStudio.cmake
    mujoco_studio/install_studio_library.sh mujoco_studio/library/patches)
  if(EXISTS "${_repo}/${_stale}")
    message(FATAL_ERROR "${_stale} must be gone; mujoco_studio owns it")
  endif()
endforeach()

file(READ "${_package}/CMakeLists.txt" _build_file)
if(_build_file MATCHES "install_studio_library")
  message(FATAL_ERROR "mujoco_studio/CMakeLists.txt still refers to install_studio_library.sh")
endif()

file(READ "${_package}/package.xml" _manifest)
foreach(_ros_dep roscpp rclcpp rospy rclpy _msgs)
  string(FIND "${_manifest}" "${_ros_dep}" _pos)
  if(NOT _pos EQUAL -1)
    message(FATAL_ERROR "mujoco_studio/package.xml must stay ROS-agnostic; found '${_ros_dep}'")
  endif()
endforeach()

foreach(_consumer mujoco_ros mujoco_nexus_sim)
  file(READ "${_repo}/${_consumer}/package.xml" _manifest)
  if(NOT _manifest MATCHES "<depend>mujoco_studio</depend>")
    message(FATAL_ERROR "${_consumer}/package.xml must depend on mujoco_studio")
  endif()
endforeach()

set(_hooks "${_repo}/.pre-commit-config.yaml")
if(NOT EXISTS "${_hooks}")
  message(FATAL_ERROR "${_hooks} not found")
endif()
file(STRINGS "${_hooks}" _excludes REGEX "^[ \t]*exclude:")
foreach(_line IN LISTS _excludes)
  if(_line MATCHES "mujoco_studio")
    message(FATAL_ERROR "pre-commit must check the owned Studio sources; found '${_line}'")
  endif()
endforeach()
