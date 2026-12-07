Services, Actions, and Runtime Parameters
=========================================

Service names below are relative to the server namespace, usually ``/mujoco_server``.

Simulation Control
------------------

``set_pause`` (``mujoco_ros_msgs/SetPause``)
  Pauses or resumes the simulation.

``reset`` (``std_srvs/Empty``)
  Resets the current simulation state.

``reload`` (``mujoco_ros_msgs/Reload``)
  Reloads the current model or loads a replacement model string/path from the request.
  On the Studio host the stock reload is not supported yet. To pick up a world file edit with the robot kept, use **Reload world** in the Studio **Simulation** menu or the Control API. There is no ROS service for Reload world in this release.

``shutdown`` (``std_srvs/Empty``)
  Requests server shutdown.

``set_rt_factor`` (``mujoco_ros_msgs/SetFloat``)
  Changes the desired real-time factor.

``load_initial_joint_states`` (``std_srvs/Empty``)
  Re-applies configured initial joint positions and velocities.

``get_loading_request_state`` (``mujoco_ros_msgs/GetStateUint``)
  Reports the current loading request state.

``get_sim_info`` (``mujoco_ros_msgs/GetSimInfo``)
  Returns model path, validity, load count, loading state, pause state, pending step count, measured real-time factor, and desired real-time factor.

Runtime Model Attach And Detach
-------------------------------

The Studio host can add a body tree to the running model and remove one, keeping the simulation state.

``attach_model`` (``mujoco_ros_msgs/AttachModel``)
  Attaches a child model under ``parent_name`` (a body, a frame, or ``world``) and returns ``attached_body_name``. An empty ``parent_name`` is rejected rather than treated as ``world``.
  Set exactly one of ``mjcf`` (the MJCF text) or ``model_path`` (a file path); setting both or neither is rejected.
  The child's ``worldbody`` must hold exactly one named top-level body. A relative ``model_path`` is relative to the server process's working directory. Meshes and textures the file names are read from the file's own directory, honouring its ``meshdir`` / ``texturedir``. A missing asset fails the request. An in-process ``mjSpec`` cannot cross ROS, so that input exists only in the Python and C++ APIs.

``detach_body`` (``mujoco_ros_msgs/DetachBody``)
  Deletes the body named ``body_name`` and its whole subtree. Any body can be detached, including bodies of the original robot. Removing part of the robot can leave joints, actuators, sensors, or controllers that expect it in a state nobody checked, so detach robot bodies only when you know what depends on them.

Both services report failure through ``success`` and ``status_message``. A refused or failed request leaves the running model unchanged.
They need the matching ``admin_hash`` in eval mode, like the other mutating calls.

When the new model has a different size, the state is carried over by name: joints and actuators that survive keep their ``qpos``, ``qvel``, ``ctrl`` and ``act`` values, matched by joint or actuator name (an unnamed joint is matched by its body's name plus its position among that body's joints; a joint on an unnamed body refuses the request). Simulation time is kept. New degrees of freedom start at their model defaults. If the carry-over cannot be mapped, the request fails and the prior model stays live.

Attached content is objects only: bodies, geoms, joints, actuators, sensors and the like. Plugins and plugin configuration in the child are not loaded.

The Python ``MujocoEnv`` offers the same operations (see :doc:`/python_bindings/python_bindings`) and also accepts an in-process ``mjSpec``. One difference: Python raises ``RuntimeError`` for a refused or failed request, including a missing admin hash, whereas ``pause`` returns ``False`` when refused.

State and Property Services
---------------------------

``get_body_state`` / ``set_body_state``
  Read or update a body by body name or by a geom belonging to that body. The setter can selectively apply pose, twist, mass, and qpos reset behavior. Changing a body's inertial frame (``ipos`` / ``iquat``) is rejected when the body is compiled as MuJoCo ``simple`` (MuJoCo ≥ 3.11 would otherwise abort via ``mju_error``). Declare ``simple="false"`` on the body in MJCF if runtime inertial-frame edits are required.

``get_geom_properties`` / ``set_geom_properties``
  Read or update geom type, body mass, friction, and size fields. Mass and inertia edits that go through ``mj_setConst`` keep a weld equality's runtime ``relpose`` when that pose was set through ``set_eq_constraint_parameters`` (the write clears MuJoCo's "re-derive relpose" flag).

``get_eq_constraint_parameters`` / ``set_eq_constraint_parameters``
  Read or update equality constraint parameters by name, including active state, solver parameters, anchor/relative pose fields, torquescale, and polynomial coefficients. Both calls take the physics lock and fail with a status message when no model is loaded. For welds, only the 7 ``relpose`` values are read or written; writing ``relpose`` clears the flag that would let a later ``mj_setConst`` (for example after a mass edit) overwrite it.

``get_gravity`` / ``set_gravity``
  Read or update the simulation gravity vector.

``get_plugin_stats`` (``mujoco_ros_msgs/GetPluginStats``)
  Returns plugin load/reset timing and exponential moving averages for control, passive, render, and last-stage callbacks.

Step Action
-----------

``step`` (``mujoco_ros_msgs/StepAction``)
  Steps a paused simulation for ``num_steps`` MuJoCo steps. Feedback reports ``steps_left``. The action succeeds when all requested steps complete and is preempted if the simulation is unpaused, reset, shut down, or the action is canceled.

Admin Hash
----------

Protected requests include an ``admin_hash`` field.
When ``eval_mode`` is disabled, the server accepts the operations normally.
When ``eval_mode`` is enabled, mutating or sensitive operations require the request hash to match the hash configured at launch.

Runtime Parameters
------------------

ROS 1 exposes ``mujoco_ros/SimParams`` through dynamic reconfigure.
ROS 2 exposes the same runtime tuning surface as standard node parameters on ``/mujoco_server``.
The parameter names are intentionally flat and match the ROS 1 dynamic reconfigure names.

The most important user-facing groups are:

* Pause/resume through ``running``.
* Runtime ``admin_hash`` updates.
* Physics options: integrator (``0..4``, including Discrete), friction cone, Jacobian type, and solver.
* Algorithmic options: timestep, solver iterations/tolerances, CCD, and SDF iteration settings.
* Physical options: gravity, wind, magnetic field, density, viscosity, and impedance ratio.
* MuJoCo enable/disable flags such as gravity, contact, actuation, warmstart, and related solver/runtime flags.

``unpause`` is a startup parameter.
Use ``running`` for runtime pause/resume through dynamic reconfigure in ROS 1 or ``ros2 param set`` in ROS 2.

Example ROS 2 runtime updates:

.. code-block:: bash

   ros2 param set /mujoco_server running false
   ros2 param set /mujoco_server timestep 0.002
   ros2 param set /mujoco_server gravity "0 0 -3.71"

Use services for scripted state changes and runtime parameters for interactive physics tuning.

Plugin Services
---------------

``/sensors/register_noise_models``
  Provided by ``mujoco_ros_sensors``. Registers per-sensor noise models.

``/set_mocap_state``
  Provided by ``mujoco_ros_mocap_plugin``. Applies a ``mujoco_ros_msgs/MocapState`` to named mocap bodies.
