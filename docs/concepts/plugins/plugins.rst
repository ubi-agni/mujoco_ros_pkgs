Plugin System
=============

MuJoCo ROS uses pluginlib to load simulation extensions at runtime. The core server owns MuJoCo's global callback hooks and dispatches them to each loaded ``MujocoPlugin`` instance.

Plugin Configuration
--------------------

Plugins are configured under the ``MujocoPlugins`` parameter.
The server first searches within its private namespace and then globally.

.. code-block:: yaml

   MujocoPlugins:
     - type: package_name/PluginClass
       custom_option: 1.0
     - type: other_package/OtherPlugin

Each entry must provide ``type``. Additional keys are passed to that plugin as its configuration.

Lifecycle
---------

``Discovery``
  The server finds the ``MujocoPlugins`` list on the parameter server.

``Registration``
  Each list entry is checked and the plugin type is resolved through pluginlib.

``Instantiation``
  The plugin instance is created and receives its ROS node handle, configuration, and owning ``MujocoEnv``.

``Load``
  After the MuJoCo model and data exist, the plugin receives ``mjModel`` and ``mjData`` pointers and can bind model-specific resources.

``Run``
  The server calls plugin callbacks while stepping physics and rendering.
  Callback order follows the load order.

``Unload``
  Plugins are unloaded when the server shuts down or reloads the model.

Runtime model edits
-------------------

A plugin changes compiled model parameters only through ``ServerContext::SubmitModelEditBatch`` (named DOF, actuator, body
inertial and geom friction fields) and reads the result with ``PollModelEditBatch``. The Core applies an accepted batch between physics steps. Never ``const_cast``
the ``const mjModel*`` a callback receives; the model is read-only to plugins. ``PollModelEditBatch`` returns ``nullopt``
while the batch is pending and hands out the completed result exactly once; polling the same id again throws
``std::invalid_argument``, so drop the id after the first answer. A batch that touches a field with an edit already pending
is rejected at submit. Batches are applied while the simulation is paused too, before the first step that follows.
At runtime only ``gaintype`` FIXED or AFFINE and ``biastype`` NONE or AFFINE are accepted, and ``ctrllimited = 1`` needs a
compiled ``ctrlrange`` with lower < upper. Edits survive Reset and are dropped when the
model is reloaded, so re-submit them after ``Load``.

Per-step damping and frictionloss
---------------------------------

A plugin that must change a joint's ``damping`` or ``frictionloss`` every step (for example at 1 kHz) does not use
batches. In ``Load`` it calls ``ServerContext::claim_dof_param(joint, field)`` with ``kDofDamping`` or
``kDofFrictionloss`` and keeps the returned handle. It then calls ``DofParamWriter::set(handle, value)``, which writes
the live model immediately. ``set`` is legal only in ``Load`` and in the last-stage callback; elsewhere (Control,
Passive) it throws, because MuJoCo reads those values before those callbacks and the write would land a step late.
Call ``set`` only from the physics thread, the one that runs ``Load`` and the last-stage callback; from any other
thread (for example a plugin's own worker) it throws ``std::logic_error``, as does ``claim_dof_param``.
``value`` must be finite and ``>= 0``. Core does not floor it: a ``frictionloss`` of ``0`` can drop that friction row,
which changes the constraint count.

* One writer per key: a claimed ``(joint, field)`` rejects batches, and a pending batch blocks the claim.
* A claim lasts until the plugins are unloaded or the model is reloaded. Core restores the claim-time values only if
  the same model is still live; after a reload, recompile or shutdown the model was replaced and nothing is restored.
* A write is not a batch edit and does not mark the model as edited, so it is not carried into the spec by itself.
  If another edit marks the model edited, the next SpecEditor recompile copies the model back into the spec and can
  bake the current claimed damping or frictionloss into it. Known gap: avoid recompiling while a claim is active, or
  re-claim and re-seed after the recompile.
* Only the Studio host opens the write window; the test-only ``MujocoEnv`` does not, so claiming throws there.

``ModelEditBatch::body_edits`` holds ``BodyInertialEdit`` entries: a body name plus optional ``mass``, ``com`` (``body_ipos``),
principal ``inertia`` and ``inertia_quat`` (``body_iquat``, normalized on write). ``ModelEditBatch::geom_edits`` holds
``GeomFrictionEdit`` entries: a geom name plus optional ``friction`` (slide, spin, roll). Only the fields you set are
written, so partial edits are allowed. Any invalid present field (unknown name, non-finite value, non-positive mass or
inertia, negative friction) rejects the whole batch with a reason that ``PollModelEditBatch`` returns; nothing is written.
A MuJoCo ``simple`` body does not accept ``com`` or ``inertia_quat``: such an edit rejects the whole batch, while a
mass-only or principal-inertia-only edit is accepted when valid. Body edits re-run ``mj_setConst`` while preserving
``qpos``.

Plugin control
--------------

``ServerContext`` exposes ``PluginControlApi``. ``RequestShutdown(admin_hash)`` asks the host to shut down through the same
path as the UI quit, and needs the same admin hash as ``RequestPause``. It returns ``false`` and logs when the request is
rejected; it never throws into the plugin. It is wired on the Studio host only, not on the legacy test-only ``MujocoEnv``.

Offscreen camera visuals
------------------------

A plugin opens an ``OffscreenCameraHandle`` and sets visuals on it with ``SetVisualOptions(mjvOption)``,
``SetVisualFlag(mjVIS_*, bool)`` and ``SetGeomGroup(group, bool)``. The options apply to that consumer's renders.

.. warning::

   A camera retains one latest frame, so all open consumers of one camera must share one visual option set. Setting a
   second, different option set while another consumer of that camera is open (for example the ROS image publisher) throws
   ``std::logic_error``. A plugin therefore cannot customize visuals on a camera another consumer already has open; open a
   dedicated camera instead. Opening a camera whose open consumer already uses custom options also throws. Per-consumer pixel isolation on one camera is not provided yet.

Callbacks
---------

Plugins override only the callbacks they need:

* ``controlCallback`` runs from MuJoCo's control callback.
* ``passiveCallback`` runs from MuJoCo's passive callback.
* ``lastStageCallback`` runs at the end of a physics step, before the offscreen render turn for that step.
  On the Studio host, a plugin opens a camera with ``ServerContext::open_offscreen_camera(name, cadence, planes)``, which
  returns an ``OffscreenCameraHandle`` (see `Offscreen camera visuals`_ for its visual setters and the one-option-set
  limit). ``lastStageCallback`` reads the previous completed frame with ``AcquireLatest(plane)``. The lease field
  ``simulation_time_ns`` is the simulated time of the rendered state, not wall clock. ``AcquireLatest`` throws
  ``std::logic_error`` once the host has bound another model, so reopen the handle after ``Load``. Do not open the handle
  from ``lastStageCallback`` or other step callbacks; open it from ``load``. The ``MujocoEnv::OpenOffscreenCamera`` /
  ``EnableFrames`` / ``TakeLatest`` API exists only on the test-only ``MujocoEnv`` and is not the plugin path.
* ``renderCallback`` can add visualization geoms before a GUI or offscreen scene is rendered.
* ``reset`` lets a plugin clear internal state after a simulation reset.

.. warning::

   A plugin must not replace MuJoCo's global callback functions directly. The server owns those hooks so it can resolve the active environment and dispatch to all loaded plugin instances.

Reload Behavior
---------------

On reload, the server unloads plugins, reloads the model/data, reads plugin configuration again, and loads plugins again.
Configuration changes therefore only require a reload, not a full server restart.
