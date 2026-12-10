get_filename_component(_MUJOCO_ROS_PREFIX "${CMAKE_CURRENT_LIST_DIR}/../../.." ABSOLUTE)

find_library(_MUJOCO_ROS_MUJOCO_LIB
  NAMES mujoco libmujoco.so
  PATHS "${_MUJOCO_ROS_PREFIX}/lib"
  NO_DEFAULT_PATH
)

if(NOT _MUJOCO_ROS_MUJOCO_LIB)
  message(FATAL_ERROR "mujoco_ros: installed libmujoco not found under ${_MUJOCO_ROS_PREFIX}/lib")
endif()

if(NOT TARGET mujoco::mujoco)
  add_library(mujoco::mujoco SHARED IMPORTED GLOBAL)
  set_target_properties(mujoco::mujoco PROPERTIES
    IMPORTED_LOCATION "${_MUJOCO_ROS_MUJOCO_LIB}"
    INTERFACE_INCLUDE_DIRECTORIES "${_MUJOCO_ROS_PREFIX}/include"
  )
endif()

# The test-only MujocoEnv owner is installed only when mujoco_ros was built with tests. It is never part of the
# package libraries: downstream test suites link mujoco_ros::mujoco_ros_test_env explicitly.
if(EXISTS "${_MUJOCO_ROS_PREFIX}/lib/libmujoco_ros_test_env.so" AND NOT TARGET mujoco_ros::mujoco_ros_test_env)
  add_library(mujoco_ros::mujoco_ros_test_env SHARED IMPORTED)
  set_target_properties(mujoco_ros::mujoco_ros_test_env PROPERTIES
    IMPORTED_LOCATION "${_MUJOCO_ROS_PREFIX}/lib/libmujoco_ros_test_env.so"
    INTERFACE_INCLUDE_DIRECTORIES "${_MUJOCO_ROS_PREFIX}/include/mujoco_ros_test_env"
    INTERFACE_COMPILE_DEFINITIONS "MJR_BUILD_TESTING=1"
  )
endif()

# The test-only Studio ROS embed harness is installed only when mujoco_ros was built with tests.
if(EXISTS "${_MUJOCO_ROS_PREFIX}/lib/libmujoco_ros_studio_test_support.so" AND NOT TARGET mujoco_ros::mujoco_ros_studio_test_support)
  add_library(mujoco_ros::mujoco_ros_studio_test_support SHARED IMPORTED)
  set_target_properties(mujoco_ros::mujoco_ros_studio_test_support PROPERTIES
    IMPORTED_LOCATION "${_MUJOCO_ROS_PREFIX}/lib/libmujoco_ros_studio_test_support.so"
    INTERFACE_INCLUDE_DIRECTORIES "${_MUJOCO_ROS_PREFIX}/include"
    INTERFACE_LINK_LIBRARIES "mujoco_ros::mujoco_ros_studio"
  )
endif()

set(mujoco_FOUND TRUE)
set(mujoco_INCLUDE_DIRS "${_MUJOCO_ROS_PREFIX}/include")
set(mujoco_LIBRARIES mujoco::mujoco)

# The exported RenderCore target references OSMesa::OSMesa only when the
# package was configured with OSMesa.  Load the bundled module before the
# exported targets are consumed by downstream packages.
if("@_MUJOCO_RESOLVED_OFFSCREEN_BACKEND@" STREQUAL "OSMESA")
  list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_LIST_DIR}")
  find_package(OSMesa REQUIRED)
  list(POP_BACK CMAKE_MODULE_PATH)
elseif("@_MUJOCO_RESOLVED_OFFSCREEN_BACKEND@" STREQUAL "EGL")
  find_package(OpenGL COMPONENTS OpenGL EGL REQUIRED)
elseif("@_MUJOCO_RESOLVED_OFFSCREEN_BACKEND@" STREQUAL "GLFW")
  find_library(_MUJOCO_ROS_GLFW libglfw.so.3)
  if(NOT _MUJOCO_ROS_GLFW)
    message(FATAL_ERROR "mujoco_ros: libglfw.so.3 required for GLFW offscreen RenderCore")
  endif()
endif()
