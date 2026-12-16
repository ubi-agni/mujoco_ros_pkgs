Configuration
=============

MuJoCo ROS configuration is intentionally parameter-driven. Launch files load YAML into the ROS parameter server, the server reads those parameters during setup and reload, and plugins receive their own nested configuration through ``MujocoPlugins``.

Runtime Options
---------------

Runtime Options are the typed contract for reading and updating active MuJoCo
``mjOption`` fields. ROS 1 exposes the same field names through dynamic
reconfigure. ROS 2 exposes them as regular node parameters. Python exposes
``env.runtime_options`` and ``env.apply_runtime_options({...})``.

Supported field names match ``RuntimeOptionsSnapshot``:

* Enumerations: ``integrator``, ``cone``, ``jacobian``, ``solver``
* Scalars: ``timestep``, ``iterations``, ``tolerance``, ``ls_iterations``,
  ``ls_tolerance``, ``noslip_iterations``, ``noslip_tolerance``,
  ``ccd_iterations``, ``ccd_tolerance``, ``sdf_iterations``,
  ``sdf_initpoints``, ``density``, ``viscosity``, ``impratio``, ``margin``
* Space-delimited arrays: ``gravity``, ``wind``, ``magnetic``, ``solimp``,
  ``solref``, ``friction``
* Disable flags: ``constraint_disabled``, ``equality_disabled``,
  ``frictionloss_disabled``, ``limit_disabled``, ``contact_disabled``,
  ``passive_disabled``, ``gravity_disabled``, ``clampctrl_disabled``,
  ``warmstart_disabled``, ``filterparent_disabled``, ``actuation_disabled``,
  ``refsafe_disabled``, ``sensor_disabled``, ``midphase_disabled``,
  ``eulerdamp_disabled``
* Enable flags: ``override_contacts``, ``energy``, ``fwd_inv``,
  ``inv_discrete``, ``multiccd``, ``island``

``integrator`` is the MuJoCo integer enum ``0`` Euler, ``1`` RK4, ``2`` Implicit,
``3`` Implicitfast, ``4`` Discrete (``mjINT_DISCRETE``). ROS 1 dynamic reconfigure
and ROS 2 parameter descriptors expose those labels; Python and the typed
Runtime Options patch use the integer. Values outside ``0..4`` are rejected.

``passive_disabled`` disables both spring and damper forces. ``island`` is
``true`` by default (constraint islanding on, as in MuJoCo); setting it to
``false`` sets MuJoCo's ``mjDSBL_ISLAND``. ``multiccd`` is likewise ``true`` by
default (multi-point convex collision detection on, as in MuJoCo); setting it
to ``false`` sets ``mjDSBL_MULTICCD``.

Legacy short names such as ``ls_iter``, ``noslip_tol``, and ``ccd_iter`` are
still accepted by the parser.

Updates use one transaction boundary. A rejected patch leaves every effective
field unchanged and does not advance the Options Epoch. Validation failures
identify the offending field. Python raises ``ValueError`` with
``field + ": " + message``; C++ and ROS adapters surface the same text.

During the Loading Window — from a model replacement request through completion
of model setup and generation activation — ``GetRuntimeOptions`` and
``ApplyRuntimeOptions`` reject with ``Runtime Options unavailable during
Loading Window``. Python raises ``RuntimeError`` with that message. Startup-only
patches may be supplied before the first model load through constructor
``runtime_options`` or ``SetPendingRuntimeOptions``; after loading begins that
path closes with ``Runtime Options startup options are unavailable after
loading begins``.

Camera Configuration
--------------------

MuJoCo cameras can publish ROS image streams without loading the sensors plugin.
Configure each named camera under ``cam_config/<camera_name>``:

.. code-block:: yaml

   cam_config:
     workspace_cam:
       stream_type: 7
       frequency: 15
       width: 720
       height: 480
       use_segid: true
       topic: cameras/workspace_cam
       name_rgb: rgb
       name_depth: depth
       name_segment: segmented

``stream_type`` is a bit mask: RGB is ``1``, depth is ``2``, and segmentation is ``4``.
Add values to enable multiple streams; ``7`` enables all three.

The default topic layout is:

* ``cameras/<camera_name>/rgb/image_raw``
* ``cameras/<camera_name>/rgb/camera_info``
* ``cameras/<camera_name>/depth/image_raw``
* ``cameras/<camera_name>/depth/camera_info``
* ``cameras/<camera_name>/segmented/image_raw``
* ``cameras/<camera_name>/segmented/camera_info``

Relative ``topic`` values are resolved in the server namespace.
Absolute topics are used as provided. Rendering is lazy: an offscreen camera only renders the streams that currently have image or camera-info subscribers.

Python offscreen consumers add demand independently from ROS subscribers.
``OffscreenCameraConfig::EnableFrames`` registers the same kind of RenderCore consumer for plugin and
in-process callers. ``SetGeomGroup`` and ``SetVisualFlag`` do not register one. Their requests use the same
``RenderCore`` capture as ROS publication. A
Python request can therefore force a capture without replacing the configured
ROS cadence. When both paths consume a frame, the camera-specific capture
identity is shared.

Python borrowed frames are read-only NumPy views backed by a frame lease. The
lease keeps the committed storage alive for the borrowed-view context. Use the
copying buffer API when the data must remain stable across later captures,
camera resize, or reload. Reload advances the frame generation and invalidates
old Python camera handles. A borrowed view already acquired keeps its lease
and remains readable. Acquire a new handle after reload.

Requesting RGB, depth, or segmentation when that plane is not enabled by
``stream_type`` is a terminal error. It does not produce an empty frame.

Offscreen RenderCore and Frame Boundary
---------------------------------------

Offscreen rendering is coordinated by the core package through ``RenderCore``,
which owns the ``Render Backend`` and the transport-neutral ``Frame Boundary``.
``CreateRenderBackend()`` returns the Filament-based ``mjrf`` backend when
offscreen is enabled: RGB, depth (float32 metres), and segmentation. The
standalone ``mujoco_ros_render_core`` library links ``mujoco`` / Studio ``mjrf``.
Its public include graph does not depend on ROS headers, ``MujocoEnv``,
pluginlib, or the visible Studio UI. Visible GUI rendering remains outside this
target.

Configure the visible Studio GUI with ``WITH_GUI`` (``ON`` or ``OFF``) and
offscreen cameras with ``OFFSCREEN`` (``ON`` or ``OFF``). ``OFFSCREEN=ON``
builds the mjrf path; ``OFFSCREEN=OFF`` disables offscreen RenderCore. CPU vs
GPU is a runtime Vulkan device choice (same code path): a GPU ICD when one
enumerates a device, otherwise lavapipe from ``mesa-vulkan-drivers``. There is
no CMake ``OFFSCREEN_BACKEND`` / OSMesa / EGL selector. Offscreen rendering does
not need a display server (``DISPLAY`` / Xvfb). A Vulkan loader and at least one
driver (for example ``libvulkan1`` and ``mesa-vulkan-drivers``) must be
installed; if no usable device is found, ``Initialize`` returns
``kBackendUnavailable``. A display is only needed for a visible UI.

The Frame Boundary owns a bounded pool of frame slots and byte storage. Model
load and camera reconfiguration compute required capacity from camera layout and
Python history depth. When configured demand exceeds the RenderCore budget,
model setup fails loudly with an explicit error such as ``configured frame slot
capacity ... exceeds RenderCore frame boundary budget ...`` or ``configured
frame byte capacity ... exceeds RenderCore frame boundary byte budget ...``. The
server does not substitute empty frames or shrink history silently.

At runtime, capacity pressure is reported through explicit non-terminal
``FrameStatusCode`` values such as ``kFrameSlotsExhausted`` (no free slot for a
new capture) and ``kGenerationCapacityExhausted`` (retained old-generation
leases block reconfiguration). These are not collapsed into
``kTerminalError``; rendering may remain unavailable until leases release and
the caller retries.

On the Studio host, offscreen submit waits for the in-flight render turn (at
most one turn; due captures are never dropped). That host-level wait is not
selected by ``render_backpressure_policy``.

``render_backpressure_policy`` has no effect: only the test-only C++ ``MujocoEnv``
path read it, and that path no longer exists. No host reads it now. The knob is
also gone from ``SimParams.cfg``. The Python Studio bindings do not expose it.

Backend and graphics-context integrity failures are terminal. Examples include
``render backend is disabled``, ``backend is not initialized``, and
``graphics context initialization failed``. Consumers observe these through
``FrameStatusCode::kTerminalError``, ``kBackendFailure``, or
``kBackendUnavailable`` (see ``IsContextIntegrityFailure``) rather than blank
images.

Initial Joint States
--------------------

Initial joint states are configured as maps from MuJoCo joint names to string values:

.. code-block:: yaml

   initial_joint_positions:
     joint_map:
       hinge_joint: "0.0"
       ball_joint: "1 0 0 0"
       free_joint: "0 0 1 1 0 0 0"

   initial_joint_velocities:
     joint_map:
       hinge_joint: "0.0"
       ball_joint: "0 0 0"
       free_joint: "0 0 0 0 0 0"

The legacy ``mujoco_server`` applies the values when the model loads, resets or reloads, and when ``load_initial_joint_states`` is called.
The Studio host starts with these parameters set but applies them only when ``load_initial_joint_states`` is called; a load, reset or reload does not apply them.

Evaluation Mode
---------------

``eval_mode`` restricts operations that should not be available during evaluation.
Requests that change simulation state include an ``admin_hash`` field; in evaluation mode the request hash must match the server's configured hash.
The sensors plugin also suppresses ground-truth topics in evaluation mode.
