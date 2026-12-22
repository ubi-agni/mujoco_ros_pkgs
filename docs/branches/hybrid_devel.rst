``hybrid-devel``
================

``hybrid-devel`` is the integration line for the hybrid ROS 1 / ROS 2 packages
(2.x). Feature work and direct maintainer fixes land here first.
Stable releases and ``vX.Y.Z`` tags live on :doc:`hybrid_main`.

It supports ROS 1 and ROS 2 from a shared MuJoCo core and replaces the older
split ROS 1 / ROS 2 package layout.

Single Source of Truth
----------------------

The guiding philosophy is to keep simulation behavior in one implementation and isolate ROS-version differences at the boundary. Physics, loading, rendering, threading, camera setup, and most environment logic should remain shared. ROS-specific code lives in adapter layers such as ``ros_one`` and ``ros_two``.

This keeps fixes to MuJoCo behavior from being duplicated across ROS versions and makes branch drift visible: if code changes physics semantics, it should normally change the shared core, not a ROS-specific copy.

ROS 1 Parity
------------

The ROS 1 side of ``hybrid-devel`` preserves the user-facing feature set from ``noetic-devel`` for launch behavior, services/actions, camera streams, dynamic reconfigure, plugin loading, ros_control, sensors, laser, mocap, and practical migration paths for existing ROS 1 users.

Architecture
------------

The branch generates a ROS-version header from ``ROS_VERSION`` and uses it to select ROS 1 or ROS 2 code paths at compile time.

.. figure:: images/hybrid-architecture.svg
   :alt: One shared core implementation compiles against exactly one of two adapter layers, selected by the ROS_VERSION header at compile time -- ros_one adapters feeding the ROS 1 ecosystem, or ros_two adapters feeding the ROS 2 ecosystem.
   :width: 85%

   Any given build contains exactly one adapter layer, not both -- the branch happens at compile time, not at runtime.

Public headers are renamed to ``.hpp`` and include ROS-specific APIs through:

* ``mujoco_nexus/ros/ros_version.hpp`` (generated from ``ROS_VERSION``)
* ``mujoco_nexus/ros/ros_one/server_context.hpp``
* ``mujoco_nexus/ros/ros_two/server_context.hpp``
* ``mujoco_nexus/ros/ros_one/plugin_utils.hpp``
* ``mujoco_nexus/ros/ros_two/plugin_utils.hpp``

Source files are split similarly:

* Studio host package: ``mujoco_studio`` (``library/`` sources and ``ConfigureStudio``)
* transport-free core package ``mujoco_nexus``: ``middleware/*`` (Simulation Control API, ``PluginHost``, ``RuntimeOptions``), ``studio/*`` (Studio server & adapter, Control API handlers), ``rendering/*`` (``RenderCore``), ``offscreen_*``, the description bundle; sole stager of ``libmujoco_studio.so``; no ROS middleware
* test-only Studio ROS harness: ``test_support/*`` (``mujoco_ros_studio_test_support`` library; never linked in production)
* plain server package: ``mujoco_nexus_sim`` (``mujoco_server`` entry point, no ROS middleware)
* ROS 1 adapters under ``src/ros_one``
* ROS 2 adapters under ``src/ros_two``

Module ownership inside that shared core is documented under :doc:`../architecture/overview/overview`.

Launch Differences
------------------

The ROS 1 server launch file lives directly at ``mujoco_ros/launch/launch_server.launch`` so source/devel-space includes match the install-space layout.
ROS 2 launch files live under ``mujoco_ros/launch/ros2`` and use the ``.launch.xml`` suffix to avoid ROS 1 recursive launch-file ambiguity.
The ROS 2 launch file mirrors the ROS 1 options but uses ROS 2 launch substitutions, ROS 2 logging arguments, and ``<param from=...>`` for YAML input.

ROS 2 Control
-------------

``hybrid-devel`` uses ``mujoco_ros_control`` as the active hybrid control package.
The ROS 1 side keeps the ``ros_control`` plugin and ``DefaultRobotHWSim`` path.
The ROS 2 side provides the MuJoCo control plugin and ``MujocoRosSystem`` in the same package.
The older ``mujoco_ros2_control`` and ``mujoco_ros2_control_system`` packages are not the intended long-term active control path.

Plugin Porting
--------------

The bundled sensors, laser, mocap, and control plugins have hybrid implementations, Python bindings, example launch files, and package-level tests.
ROS 1 devel/install builds, ROS 2 builds, and CI jobs are in place.
