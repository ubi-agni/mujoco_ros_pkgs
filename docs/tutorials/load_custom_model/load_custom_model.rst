Loading a Custom MuJoCo Model
=============================

Standalone MJCF or MJB
----------------------

Use the ``modelfile`` launch argument to start the server with your own MuJoCo XML or MJB file:

.. code-block:: bash

   roslaunch mujoco_ros launch_server.launch \
     use_sim_time:=true \
     modelfile:=/absolute/path/to/model.xml

The default model is ``$(find mujoco_ros)/assets/pendulum_world.xml``.

URDF / SRDF into an MJCF world
------------------------------

Prefer the description bundle when the robot is a URDF (optional SRDF) that should be
composed into a world MJCF. Set ``urdf_source:=file`` (or ``topic``) and pass
``modelfile`` as the world. Empty ``modelfile`` uses the built-in default world.

.. code-block:: bash

   roslaunch mujoco_ros launch_server.launch \
     use_sim_time:=true \
     urdf_source:=file \
     urdf_path:=/absolute/path/to/robot.urdf \
     srdf_source:=file \
     srdf_path:=/absolute/path/to/robot.srdf \
     modelfile:=/absolute/path/to/world.xml

Optional attach overrides (empty keeps defaults: no prefix, ``spawn_frame``):

.. code-block:: bash

   roslaunch mujoco_ros launch_server.launch \
     use_sim_time:=true \
     urdf_source:=file \
     urdf_path:=/absolute/path/to/robot.urdf \
     modelfile:=/absolute/path/to/world.xml \
     attach_prefix:=r0_ \
     world_frame:=table_mount

See :doc:`/ros_api/mujoco_server_options/mujoco_server_options` and
:doc:`/concepts/robot_description/robot_description` for the full bundle surface
(``base_mode``, ``generate_actuators``, topic sources, ASCII STL convert).

Browser viewer with a custom model
----------------------------------

Install ``mujoco-studio==4.1.0`` and ``mujoco-studio-wasm==4.1.0``, then add
``web_viewer:=true``. Open the URL from the ``Web viewer ready`` log line.

.. code-block:: bash

   roslaunch mujoco_ros launch_server.launch \
     use_sim_time:=true \
     urdf_source:=file \
     urdf_path:=/absolute/path/to/robot.urdf \
     modelfile:=/absolute/path/to/world.xml \
     web_viewer:=true

Load Plugin Configuration
-------------------------

Plugin configuration is loaded from YAML before the server node starts.
Pass a file through ``mujoco_plugin_config``:

.. code-block:: bash

   roslaunch mujoco_ros launch_server.launch \
     use_sim_time:=true \
     modelfile:=/absolute/path/to/model.xml \
     mujoco_plugin_config:=/absolute/path/to/plugins.yaml

The file must define a top-level ``MujocoPlugins`` list.
Pluginlib lookup names use the ``mujoco_nexus_ros_*`` prefix (ROS package names
stay ``mujoco_ros*``):

.. code-block:: yaml

   MujocoPlugins:
     - type: mujoco_nexus_ros_sensors/MujocoRosSensorsPlugin

Load Initial Joint States
-------------------------

Initial joint positions and velocities are loaded from ``initial_joint_positions/joint_map`` and ``initial_joint_velocities/joint_map`` when the model is loaded, reset, or reloaded.
The Studio host applies them only when the ``load_initial_joint_states`` service is called.
Values should be strings so the ROS parameter server preserves the intended vector shape:

.. code-block:: yaml

   initial_joint_positions:
     joint_map:
       joint1: "-1.57"
       ball_joint: "1.0 0 0 0"
       free_joint: "2.0 1.0 1.06 0.0 0.707 0.0 0.707"

   initial_joint_velocities:
     joint_map:
       joint1: "-1.57"
       ball_joint: "0 0 20.0"
       free_joint: "1.0 2.0 3.0 10 20 30"

For positions, hinge and slide joints use one value, ball joints use a quaternion ``w x y z`` relative to the parent, and free joints use position ``x y z`` followed by quaternion ``w x y z`` in world coordinates.

For velocities, hinge and slide joints use one value, ball joints use angular velocity ``r p y``, and free joints use linear velocity ``x y z`` followed by angular velocity ``r p y``.

Load XML from the Parameter Server
----------------------------------

Set ``wait_for_xml:=true`` when another process will provide the model XML on the parameter server instead of passing a file path.
In normal file-based workflows, leave this disabled.
