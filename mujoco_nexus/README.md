# mujoco_nexus

The ROS-free core of the Simulation Server: Simulation Middleware Core, Studio host, robot description bundle, Control API
handlers and the web viewer listener. The flavors (`mujoco_ros`, `mujoco_nexus_dds`, `mujoco_nexus_sim`) build on it.

Check | Status
----- | ----:
Build and tests (`core` job of CI ROS 2, built without a sourced ROS) | [![CI ROS 2](https://github.com/ubi-agni/mujoco_ros_pkgs/actions/workflows/ci.ros2.yaml/badge.svg?branch=hybrid-devel)](https://github.com/ubi-agni/mujoco_ros_pkgs/actions/workflows/ci.ros2.yaml?query=branch%3Ahybrid-devel) |
Coverage of the core (nexus ctest plus the flavor suites) | [![codecov](https://codecov.io/gh/ubi-agni/mujoco_ros_pkgs/branch/hybrid-devel/graph/badge.svg?token=W7uHKcY0ly&flag=core)](https://codecov.io/gh/ubi-agni/mujoco_ros_pkgs?flags%5B0%5D=core) |

## Building

- Plain CMake: `catkin_tools` and `colcon` both build it as a `cmake` package, and it needs no ROS environment.
- The install carries an ament index marker. A plain colcon install does not put the prefix on `AMENT_PREFIX_PATH` by itself.
- `package://` URIs are resolved by the ROS flavors; the core refuses them.
