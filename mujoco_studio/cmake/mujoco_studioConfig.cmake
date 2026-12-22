# Consumers include(ConfigureStudio) after find_package(mujoco_studio).
list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_LIST_DIR}")

# catkin_package(CATKIN_DEPENDS mujoco_studio) in ROS 1 flavors only accepts packages that mark themselves as catkin
# projects; this package is plain CMake and merely speaks catkin's find_package contract.
set(mujoco_studio_FOUND_CATKIN_PROJECT mujoco_studio)
set(mujoco_studio_INCLUDE_DIRS "")
set(mujoco_studio_LIBRARIES "")
