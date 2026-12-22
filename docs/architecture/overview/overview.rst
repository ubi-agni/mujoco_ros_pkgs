Overview
========

The production server is built around one rule: the **Studio App** is the only
simulation physics owner. Simulation Middleware (ROS 1 / ROS 2 / plain DDS)
reacts to Studio — runtime option mutation, plugin lifecycle, offscreen
consumers — through focused modules behind synchronized entry points. None of
those modules is allowed to become a second owner of the model, the data, or
the step loop. The legacy C++ ``MujocoEnv`` owner is gone; extension e2e
suites run against the Studio host in-process.

Ownership map
-------------

``Studio App``
  Owns ``mjSpec`` / ``mjModel`` / ``mjData``, physics stepping, model load and
  replacement, and interactive Studio viewers.

``Simulation Middleware`` / Simulation Server
  Composes a middleware flavor with Studio: clock and observation surfaces,
  plugin loading, Runtime Options, and the Simulation Control API. It does not
  own the step loop.

``Runtime Options`` (``runtime_options.hpp``)
  Owns the typed ``RuntimeOptionsSnapshot``/``RuntimeOptionsPatch`` contract, field validation, and the mapping to and from ``mjOption``. It does not own ``mjModel``, ``mjData``, or a persistent copy of the active options — every read goes back to the live model.

``Plugin Host`` (``plugin_host.hpp``)
  Owns the set of loaded plugin adapters, callback dispatch, reset and geometry notifications, statistics, and reload ordering for that set. It does not own ``mjModel``, ``mjData``, or physics stepping.

``RenderCore`` (``rendering/render_core.hpp``)
  Owns camera descriptors, render-backend lifecycle and thread affinity, copied render snapshots, frame storage and leases, and publication-demand scheduling. It does not own Studio, ROS nodes, ROS message types, or transport timestamps.

Transport adapters (ROS 1, ROS 2, Python)
  Own parameter/message parsing, pluginlib construction, ROS node setup, and transport-specific timestamps. They translate at the boundary; they do not parse, validate, or mutate core state directly.

``MujocoEnv`` (Python)
  The Python ``MujocoEnv`` binding is an in-process attach handle to a Studio-owned host. The earlier C++ owner of the same name no longer exists.

.. figure:: images/ownership-map.svg
   :alt: Historical ownership map with MujocoEnv as owner; production now uses Studio App as physics owner with Middleware modules below it.
   :width: 100%

   Historical figure (pre-Studio ownership). Treat the prose above as current:
   Studio owns physics; Middleware modules react and must not become a second
   owner. See the glossary entries for Studio App and MujocoEnv.

See :doc:`../render_core/render_core`, :doc:`../plugin_host/plugin_host`, and :doc:`../runtime_options/runtime_options` for how each of these actually works.

Generations
-----------

Four independent counters make "which epoch does this belong to" an explicit, checkable value instead of an assumption:

.. code-block:: text

   ModelGeneration    one mjModel/mjData ownership epoch
   PluginGeneration   the adapter set loaded against one ModelGeneration
   FrameGeneration    one render layout/camera configuration
   OptionsEpoch        one successfully applied Runtime Options update

Each is a distinct type (``GenerationId<Tag>`` in ``generation.hpp``), so a ``FrameGeneration`` and a ``PluginGeneration`` cannot be compared or assigned to each other by mistake even though both are, underneath, just an integer. A render turn, a plugin dispatch, and a runtime-option update each carry the generation they were issued against, and every one of those seams rejects a call whose generation no longer matches current state rather than silently acting on stale data.

Lock order
----------

.. figure:: images/lock-order.svg
   :alt: Lock order -- physics_thread_mutex_, then PluginHost mutex, then RenderCore mutex, acquired top to bottom only, never reacquired upward.
   :width: 70%

   Fixed acquire order. Code that has released a lower lock never reaches back up the chain for one it already left.

In particular, once render or publication work has released ``physics_thread_mutex_`` (see :doc:`../render_core/render_core`), it never reacquires it while waiting on the render thread, a backend call, or a subscriber.

Reload touches all three modules, in this order
------------------------------------------------

A model reload is the one operation that has to coordinate ``PluginHost`` and
``RenderCore`` together under the Studio-owned physics lock. At a glance:

.. code-block:: text

   1. physics_thread_mutex_ acquired
   2. PluginHost::QuiesceAndDestroy()      -- old adapters gone
   3. RenderCore stops admission, cancels the current/queued render turn
   4. physics_thread_mutex_ released while RenderCore settles and any
      already-admitted render turn drains its unlocked publish tail
   5. old cameras detached from the retiring RenderCore
   6. physics_thread_mutex_ re-acquired; model/data swap; ModelGeneration++
   7. mj_forward() -- no plugin adapters exist yet, so no callbacks fire
   8. pending startup Runtime Options apply as one transaction (if any)
   9. new PluginGeneration loads and activates
   10. outside the physics lock: RenderCore reconfigures for the new
       model -- new FrameGeneration, cameras rebound, Python consumers
       rebound

The callback-free window is not incidental: it stops an old plugin instance from ever observing the new model/data pair. :doc:`../plugin_host/plugin_host` covers why that window exists and how it is enforced. :doc:`../render_core/render_core` covers the corresponding render-core lifecycle in the same detail.

Host teardown (destroy, not reload) drains consumers and joins ``RenderCore``
before ``PluginHost`` and the rest of the Studio host tear down — see
:doc:`../render_core/render_core` ("How env teardown joins RenderCore"). That
path is separate from reload and must not leave a live render thread across
executor/TF destruction.

Studio viewer roles
-------------------

Interactive Studio viewers share one simulation. The first connection is **Active**; later connections are **Passive**. Only the Active viewer can perturb bodies (native window or Active browser), commit SpecEditor changes, load or save the model, or write options and visualization flags into the shared model. A Passive viewer can observe, move its own free camera, and pause, resume, or change the speed. It cannot change the shared visualization settings: the Active viewer owns them, and the browser view follows the Active viewer. It cannot single-step while paused, unload the model, change threads, write the keyframe index, open file dialogs, or save the Studio config. It cannot quit the server either.

When the Active viewer disconnects, the Active slot stays vacant. A Passive viewer can then press **Take control**. There is no automatic promotion. A live Active viewer can lose control only to a steal: the native window can take control from an Active Web viewer, but a Web viewer never takes control from the native window. The server has one UI slot, so only the Web viewer that holds it is Active. Another browser can steal from it with force control: the slot moves to the stealer and the previous holder becomes a spectator. The host checks each Active-only operation. The UI only shows the current role. Web viewers may hold Active unless the server turns that off; see the Web Viewer section of :doc:`../../ros_api/mujoco_server_options/mujoco_server_options`.

The viewer roles do not gate the Simulation Control API, plugins, or the ROS and DDS interfaces.

SpecExplorer and SpecEditor on description bundles
----------------------------------------------------

A description-bundle Studio load may install the running model from a composed
``.mjb`` without a live ``mjSpec`` at first. SpecExplorer and SpecEditor share
one Spec. The first time either panel needs it, and only while none is attached,
the host rebuilds that Spec from the session robot cache and the world MJCF,
checks that those compose inputs still match the hash stored at load (or after
**Reload world**), and attaches it without replacing the running model. If the
cache or world file changed under the session, no Spec is attached and the panel
shows why. Opening the other panel reuses the same Spec; it does not rebuild
again while one is already present. **Reload world** or a full model reload
clears the Spec so the next panel open can seed a fresh one. SpecEditor edits
after attach own that Spec until the next clear.

SpecEditor compile
------------------

A successful SpecEditor compile (**Compile and Reload** in the SpecEditor) swaps in the new model without a reset. ``qpos``, ``qvel``, ``time``, ``ctrl``, and ``act`` carry over to the new ``mjModel`` and ``mjData``. The full last applied Runtime Options snapshot is re-applied, and plugins rebind under a new Plugin Generation. The compile does not call ``ResetPhysics``.

The carry-over needs a matching state layout. If the joint or actuator counts (``nq``, ``nv``, ``nu``, ``na``) change, or the state map mismatches (a joint's type, DOF address, or name, or an actuator's transmission, dynamics type, or name differs from the running model), the compile fails loud and the prior model stays live. Use the **Reload** button for those edits. Reload resets physics to the new model's initial state. File, buffer, and empty-model reloads always take that reset path.

When a live model edit and a SpecEditor edit change the same field of the same entity before the compile, the live model value wins. The SpecEditor value for that field is not kept. Likewise, a SpecEditor ``<option>`` edit that conflicts with the last applied Runtime Options snapshot loses on compile (see :doc:`../runtime_options/runtime_options`).

Equal-size Spec edits that recompile through SpecEditor keep that index-preserving path.
Runtime Attach and Detach are a different Control API path: they change topology and migrate by name (see below).

Runtime attach and detach
-------------------------

The Simulation Control API can attach an MJCF string, MJCF file, or (Python/C++ only) in-process ``mjSpec`` under a body, a frame, or ``world``, and can detach any body by name.
ROS exposes only ``attach_model`` and ``detach_body``.
An empty ``parent_name`` is rejected.
The child's ``worldbody`` must hold exactly one named top-level body.
Attached content is objects only; plugins and plugin config in the child are not loaded.
Detaching an original robot body is allowed and can break joints, actuators, sensors, or controllers that depended on it.

Attach and Detach join the same Prepare / success-After recompile seam as SpecEditor, but when ``nq`` / ``nv`` / ``nu`` / ``na`` change they migrate ``qpos``, ``qvel``, ``ctrl``, and ``act`` by joint or actuator name and keep simulation time.
Unnamed joints match by body name plus that body's joint order; a joint on an unnamed body refuses the request.
New degrees of freedom start at model defaults.
If migrate cannot map a survivor safely, the request fails loud and the prior model stays live.
A failed attach or detach never mutates the live product ``mjSpec`` (work happens on a staged copy).
Eval mode needs the admin hash, like other mutating Control API calls.

Reload world
------------

**Reload world** is a separate Active-only action. It re-reads the world file
named by ``modelfile``, composes the robot that the session already converted,
and compiles the result. It then swaps the model in with the same state
carry-over as SpecEditor compile: ``qpos``, ``qvel``, ``time``, ``ctrl``, and
``act`` are kept, and the compile does not call ``ResetPhysics``. Use it to
pick up world file edits such as added or moved fixtures without restarting
the server or re-converting the robot.

Reload world refuses, and the prior model stays live, when:

* the world file fails to parse or compose, or the compile fails;
* the new layout changes the joint or actuator state (``nq``, ``nv``, ``nu``,
  ``na``) or fails the state-map check;
* a live model edit that has not yet been copied into the spec is pending.

Reload world needs a session started from a description bundle (``urdf_source``
set) and the cached robot entry under the temp directory. It does not convert
the robot again, so it fails loud, keeping the prior model, when that entry is
gone. A failure of the Studio menu action is shown in the load-error banner and
logged.

Reload world rebuilds only the world and the session robot. SpecEditor
additions, plugin-added attachments, mocap poses, and ``userdata`` are not
carried over. Joints and
actuators of the robot keep their names across a successful reload. A stock
reload after a successful Reload world loads the reloaded world.

The stock **Reload** action is unchanged. It still resets physics to the new
model's initial state, and on Studio the ROS ``reload`` service and the Control
API serve it too. Use Reload world from the Studio **Simulation** menu, or from
the Control API or the ``reload_world`` service, to swap in a world edit while
keeping state. The Control API path is not gated on the viewer role.

Loading a different full model (a non-empty ``model`` in ``reload``, or a model
string or path through the Control API) replaces the world and robot the Reload
world session composed, so that session ends. A later empty Reload world then
does a stock reload of the model you loaded instead of rebuilding the earlier
world and robot.

Passive viewers, including Web viewers, see Reload world disabled.

Failure philosophy
-------------------

Every seam returns an explicit status rather than throwing away information: ``RenderStatus``/``FrameStatus`` for rendering, ``RuntimeOptionsError`` for options, ``PluginLoadFailure`` for plugins. A rejected Runtime Options patch changes nothing. A plugin that fails to load stays visible in statistics but never receives a callback. A full frame store drops the new frame and reports it rather than blocking the render thread or silently overwriting a lease a consumer still holds. Nothing is fabricated to paper over a failure that could instead be reported.
