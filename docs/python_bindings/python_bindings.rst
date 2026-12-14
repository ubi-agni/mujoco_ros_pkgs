Python Bindings
===============

The ``mujoco_nexus`` Python bindings (built by package ``mujoco_ros``; ROS flavor in ``mujoco_nexus.ros``) run a Simulation Server inside the Python process. MuJoCo Studio owns the
model, the physics loop and the window; the Middleware Core adds the ROS interface, plugins and Runtime Options.
``MujocoEnv`` attaches to both. It never owns a model or a physics loop of its own.
The bindings build in both ROS 1 and ROS 2 workspaces with ``BUILD_PYTHON_BINDINGS=ON``; the Studio host they run on is part of every ``mujoco_ros`` build.

Basic Use
---------

.. code-block:: python

   from pathlib import Path

   from mujoco_nexus.ros import MujocoEnv

   model_path = Path("/absolute/path/to/model.xml")

   with MujocoEnv(model_path=model_path) as env:
       env.step(100)
       print(env.sim_info.model_valid)

The constructor starts Studio on a worker thread and returns once the model is operational. The env starts
paused; pass ``unpause=True`` to start running. ``headless`` and ``unpause`` override ``config_files`` and
``parameters`` only when passed; a value set there otherwise stands. ``model_path`` accepts strings and ``pathlib.Path`` objects and must
name an existing file.

Lifetime
~~~~~~~~

* The model is fixed at construction. To simulate another model, shut the env down and construct a new one.
* Only one ``MujocoEnv`` may run per process at a time. A second constructor raises ``RuntimeError`` until the first
  one is shut down. Sequential envs in one process are fine.
* ``shutdown()`` (or leaving the ``with`` block) stops Studio and the ROS interface. It is idempotent. Calls on a shut
  down env raise ``RuntimeError("... not running ...")``.
* Startup fails loudly. An unsupported server parameter, an invalid startup Runtime Option, or a model Studio cannot
  load raises before the constructor returns. If Studio does not quit within 10 s, ``shutdown()`` raises and the
  process refuses further envs; restart the process.

A visible Studio (``headless=False``) needs a display. ``headless=True`` needs no display server: it uses Vulkan
software rendering (a Vulkan loader and driver must be installed) and starts no render backend when no offscreen
camera is requested. Studio stores its settings in ``$HOME/.mujoco.ini``.

Loading A URDF/SRDF Description Bundle
--------------------------------------

``MujocoEnv.from_description(...)`` lets Studio compile the initial model from URDF/SRDF files:

.. code-block:: python

   from pathlib import Path

   from mujoco_nexus.ros import MujocoEnv

   with MujocoEnv.from_description(
       urdf_path=Path("/absolute/path/to/robot.urdf"),
       srdf_path=Path("/absolute/path/to/robot.srdf"),
   ) as env:
       env.step(1)
       print(env.sim_info.model_path)

The SRDF path may be an empty string when no SRDF is needed. The base is fixed, as with
``mujoco_nexus.ros.load_model_from_description``. ``generate_actuators`` and ``attach_prefix`` map to the
``description.*`` converter options.

``MujocoEnv.from_description_topic(urdf_topic, srdf_topic="", srdf_path="", timeout=5.0, ...)`` reads the URDF
(and optionally the SRDF) from latched ``std_msgs/String`` topics, then starts like ``from_description``. A
``srdf_path`` wins over ``srdf_topic``. Missing publishers raise ``RuntimeError("Timed out ...")``.

``mujoco_nexus.ros.load_model_from_description(urdf_path, srdf_path)`` compiles a bundle into a pip
``mujoco.MjModel``/``MjData`` pair without starting a simulation.

Model With Plugin Example
-------------------------

The following example loads an installed model with a plugin, changes runtime settings, steps the simulation, and
prints simulation and plugin information.

.. literalinclude:: examples/core_plugin_example.py
   :language: python

Control And Runtime Settings
----------------------------

* ``pause()``, ``unpause()``, ``toggle_paused(paused)`` and ``is_running`` control the run state.
* ``step(num_steps=1)`` advances a paused env and blocks until the steps ran. It releases the GIL. It cannot run
  inside ``with env.lock():`` (physics is parked there), nor while another thread holds ``lock()``: it raises
  ``RuntimeError`` at once instead of waiting.
* ``set_rt_factor(factor)`` runs the simulation at ``factor`` times real time. Values above 1 run faster than real
  time, ``0.0`` is unbound (as fast as the machine allows), and ``1.0`` is real time. A negative, non-finite or
  below-minimum (``0.001``) factor raises ``ValueError`` and leaves the setting unchanged. Studio's own speed
  control stays bounded by default; only this call (or the ``rt_factor`` setting) leaves that range.
* ``get_gravity()`` / ``set_gravity([x, y, z])`` read and write the model gravity.
* ``attach_from_string(mjcf, parent_name)``, ``attach_from_path(path, parent_name)``,
  ``attach_from_spec(spec, parent_name)`` and ``detach_body(body_name)`` edit the running model while keeping
  its state. ``parent_name`` is a body, a frame or ``"world"``, and an empty string raises ``RuntimeError``; the attach calls return the attached root body
  name. ``attach_from_spec`` takes a ``mujoco.MjSpec`` and attaches a copy. A refused or failed request raises
  ``RuntimeError`` and leaves the model unchanged. In eval mode all four need the admin hash (``admin_hash=``).
  Unlike ``pause()``, which returns ``False`` when refused, an admin refusal here raises ``RuntimeError``.
  A relative ``attach_from_path`` path is relative to the process's working directory; meshes and textures are read
  from the file's own directory. ``detach_body`` removes any body and its subtree, original robot bodies included,
  which can leave joints, actuators and sensors that depended on them gone, so check what uses a body first.
  When the model size changes, state is carried over by joint and actuator name, time is kept, and new degrees of
  freedom start at their defaults. An unnamed joint is matched by its body's name plus its position among that
  body's joints; a joint on an unnamed body refuses the request. Attached content is objects only; plugins in it
  are not loaded. Over ROS only ``attach_model`` (MJCF string or file path, no ``mjSpec``) and ``detach_body``
  exist; see :doc:`/ros_api/services_and_actions/services_and_actions`.
* ``sim_info`` reports the model path, validity, pause state, pending manual steps and the real-time factor setting.
* ``handle_namespace`` is the ROS namespace of the server node (``/mujoco_server``).

In eval mode, pausing a running env and changing settings need the admin hash passed to the constructor.

``env.settings`` is a live view. ``running``, ``rt_factor`` and ``gravity`` are writable; ``eval_mode`` is read-only.
Writing any other name raises ``AttributeError``.

Log Handler
-----------

MuJoCo errors raised inside the env's engine (physics thread, setters) are routed
to the ROS log and exit the process, including in Python sessions, because
``MujocoEnv`` installs the log handler in the ROS copy of libmujoco. Calls made
through the pip ``mujoco`` module keep raising Python exceptions, because that
module has its own libmujoco.

Runtime Options
---------------

``env.runtime_options`` returns an immutable ``RuntimeOptionsSnapshot`` of the
active MuJoCo ``mjOption`` fields. ``env.apply_runtime_options(dict)`` applies a
partial patch through the same transaction path as ROS dynamic reconfigure and
ROS 2 parameters.

Field names match the configuration reference: integrator and solver settings
(``integrator`` is the MuJoCo int ``0..4``, including ``4`` for Discrete),
scalars such as ``timestep`` and ``iterations``, space-delimited arrays such as
``gravity`` and ``solimp``, disable flags ending in ``_disabled``, and enable
flags such as ``energy``. ``island`` and ``multiccd`` are on by default and map
to MuJoCo's inverted ``mjDSBL_ISLAND`` and ``mjDSBL_MULTICCD`` disable bits.
The ``set_enableflag()``, ``set_disableflag()``, ``toggle_enableflag()`` and
``toggle_disableflag()`` helpers patch single flags.

A rejected patch leaves the previous snapshot unchanged and does not advance the
Options Epoch. Validation failures raise ``ValueError`` with
``field + ": " + message``:

.. code-block:: python

   before = env.runtime_options
   with self.assertRaisesRegex(ValueError, "solimp"):
       env.apply_runtime_options({"timestep": 0.002, "solimp": "0.9 0.95"})
   self.assertEqual(before, env.runtime_options)

Constructor keyword ``runtime_options={...}`` applies a startup-only patch to
the initial model; invalid startup values raise ``ValueError`` at construction
time.

Plugins
-------

Plugin configuration can be injected at construction time with ``plugin_config``, ``config_files``, and
``parameters``. They merge in that order, so ``plugin_config`` wins over ``parameters``, which wins over
``config_files``.

``env.plugins`` returns generic bound plugin objects.
Each plugin exposes its name, type, load/reset timing, and callback timing EMAs.
``env.plugin_names`` provides a convenience list of plugin names, and ``env.plugin_stats`` the timing values.

Plugin handles reacquire the host on every property or method access. A handle kept after ``shutdown()`` raises
``RuntimeError("plugin handle belongs to a destroyed Middleware Core")`` rather than returning stale backend state.

Downstream packages can provide plugin-specific wrappers by registering with ``mujoco_nexus.ros.plugins`` when imported, or through entry points in the ``mujoco_nexus.ros.plugins`` group.
Entry point names may match the plugin type suffix, the sanitized full plugin type, or the plugin instance name.
The loaded object can be a callable wrapper class, or expose ``bind(plugin)`` / ``from_mujoco_plugin(plugin)``.

.. code-block:: python

   entry_points={
       "mujoco_nexus.ros.plugins": [
           "MyPlugin = my_package.my_plugin:MyPlugin",
       ],
   }

The same entry points are importable as dynamic submodules, for example ``import mujoco_nexus.ros.plugins.MyPlugin``.

Plugin wrappers run their backend access on the Studio physics thread. Values they return are converted to Python
objects after that access ends.

Viewer
------

``MujocoEnv(..., headless=False)`` shows Studio's window, which is the viewer. There is no separate Python viewer:
``mujoco_nexus.ros.viewer.launch()`` and ``launch_passive()`` raise ``NotImplementedError``.

Live Model And Data
-------------------

``env.model`` and ``env.data`` are live views of the model and data Studio is running. They follow the current model
across recompiles and attaches, so a kept reference stays usable. They are write-gated:

* Reading an attribute copies it under a short physics hold. Arrays come back as read-only snapshots, so
  ``data.qpos[0] = x`` raises ``ValueError``; you assign a whole attribute instead.
* Assigning outside ``with env.lock():`` or ``with env.batch_edit():`` raises ``RuntimeError``.
* Only a fixed set of fields is writable, and only inside ``lock()`` (``batch_edit()`` stages ``env.data`` only):

  * ``env.data``: ``time``, ``qpos``, ``qvel``, ``act``, ``ctrl``, ``qfrc_applied``, ``xfrc_applied``, ``mocap_pos``,
    ``mocap_quat``, ``eq_active``, ``userdata`` and ``qacc_warmstart``. Everything else is rebuilt by the next step.
  * ``env.model``: the continuous parameters of bodies (``body_mass``, ``body_inertia``, ``body_pos``, ...), geoms
    (``geom_size``, ``geom_friction``, ``geom_solref``, ...), sites, joints and dofs (``jnt_stiffness``,
    ``dof_damping``, ``jnt_range``, ...), actuators (``actuator_gear``, ``actuator_gainprm``, ``actuator_ctrlrange``,
    ...), tendons, equality constraints and cameras. These values reach the next recompile (an attach, a detach or
    a SpecEditor change). Types, ids, addresses, sizes such as ``nq``, names and counters are read-only.
  * ``env.model.opt`` and ``env.model.stat`` are read-only. Change options with ``env.apply_runtime_options({...})``:
    it validates the values and keeps them across recompiles.

  Anything else raises ``RuntimeError``. A value must have the exact shape of the field and hold finite numbers.
* ``env.model`` and ``env.data`` are not ``mujoco.MjModel`` or ``mujoco.MjData``: they cannot be passed to
  ``mujoco.mj_*`` functions or to code that expects those types. Read a field you need and use it with your own copy.
* Names and named accessors, ``vis``, and the contact, solver, warning and timer statistics are not exposed yet;
  ``contact`` raises ``NotImplementedError``.
* Two reads outside ``lock()`` are separate snapshots, so a recompile in between can give sizes from two models.
  Inside ``lock()`` they agree.

``lock()`` and ``batch_edit()`` are the two ways to write:

.. code-block:: python

   with env.lock():            # physics held: nothing steps, reads and writes see one model
       env.data.qpos = new_qpos
       env.data.qvel = new_qvel

   with env.batch_edit():      # physics runs: writes are staged, then applied together on exit
       env.data.qpos = new_qpos
       env.data.ctrl = new_ctrl

* ``lock()`` holds the physics thread for the whole body and applies each assignment at once. Keep the body short:
  Studio's window and other Control API calls wait, and fail with ``RuntimeError`` after 2 s. Nested ``lock()`` in one
  thread shares the outer hold; a second thread's ``lock()`` raises ``RuntimeError``. Leave the block on the thread
  that entered it: releasing from another thread raises ``RuntimeError`` and the hold stays. ``step()`` inside the
  block raises (see above), so step after the ``with``.
* A model edit made in ``lock()`` stays pending until the next recompile takes it (an attach or a detach does). The
  world body (row 0 of the ``body_*`` arrays) is fixed: an edit that changes it makes the next recompile raise
  ``RuntimeError`` and keep the model. While an edit is pending, ``reload_world()`` of a description-bundle model
  raises ``RuntimeError`` and keeps the model, because it cannot merge the edit; ``reload()`` discards the edit and
  lifts the refusal. Without a description-bundle session ``reload_world()`` is a stock ``reload()`` and discards the
  edit too. Values derived from an edited parameter (for example ``body_subtreemass`` after ``body_mass``) are
  recomputed only by the next recompile.
* ``batch_edit()`` does not hold physics. Assignments are checked and staged, ``env.data`` keeps showing live values,
  and a clean exit applies everything in one call. An exception in the body drops the staged writes. It stages
  ``env.data`` only; use ``lock()`` for model edits. It cannot nest and cannot be mixed with ``lock()``; both raise
  ``RuntimeError``.

Reset And Reload
----------------

``reset()``, ``reload()`` and ``reload_world()`` run through Studio's Control API and block until done. Each takes
``admin_hash=`` in eval mode and raises ``RuntimeError`` when refused or failed.

* ``reset()`` resets to the selected keyframe, or the model defaults, like Studio's Reset.
* ``reload()`` reloads the model file Studio loaded and discards the running state, including the speed: Studio takes
  it from the model again. ``env.model`` and ``env.data`` follow the new model. When the file no longer loads,
  ``reload()`` raises ``RuntimeError`` and Studio is left on an empty model (``env.model.nq`` is 0) until a later
  ``reload()`` succeeds. A reload that Studio had already started can still complete after the call timed out
  (60 s); the error says so.
* ``reload_world()`` recomposes only the world of a description-bundle model and keeps the robot and the running
  state. For a model without a description-bundle session (for example a plain ``.mjb``) it does a stock
  ``reload()`` and logs a warning. It raises when a model edit from ``lock()`` is still pending (see above).

Removed Surfaces
----------------

Studio owns the model, so some surfaces of the earlier owning ``MujocoEnv`` stay unavailable. These raise
``NotImplementedError`` with a message that names MuJoCo Studio:

* ``load_from_path()``, ``load_from_string()``, ``load_model_from_string()`` (no load after start)
* ``attach_viewer()``

These are removed: ``operational_status`` and its waits, ``render_backpressure_policy``, the ``start_*`` /
``wait_*_join`` thread controls, ``load_count``, ``sim_state``, ``filename``, the ``settings.busywait`` field, the
``python_reload_service``, and the ``mujoco_ros.rendering`` camera helpers.
