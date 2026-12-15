Robot Description
==================

URDF bundle loading
-------------------

``mujoco_ros`` can load a robot from a URDF description bundle instead of a
standalone MJCF model. The smallest installed example is a two-link robot with
primitive visual geometry only:

.. code-block:: bash

   roslaunch mujoco_ros simple_visual_robot.launch

.. code-block:: bash

   ros2 launch mujoco_ros simple_visual_robot.launch.py
   ros2 launch mujoco_ros simple_visual_robot.launch.xml

The example URDF lives at
``mujoco_ros/examples/robot_description/simple_visual_robot.urdf``. Its root
link is named ``chassis`` rather than ``base_link`` so the converter exercises
the inferred-root path instead of relying on a conventional link name.

This example intentionally uses only URDF primitive visual geometries
(``box`` and ``cylinder``). When a link has primitive visuals but no collision
geometry, the converter mirrors those primitives into collision geometry before
handing the URDF to MuJoCo so the resulting robot has real geoms in the
Simulation Model.

Mesh ``filename`` URIs are normalized before MuJoCo parse. MuJoCo 3.3.6 also
does not load ``.glb``, and only loads **binary** STL (and OBJ), not ASCII
STL -- both are handled as an explicit pipeline before the mesh reaches
MuJoCo:

.. figure:: images/mesh-pipeline.svg
   :alt: A URDF mesh URI is resolved by kind, then GLB visuals are rewritten in memory to STL, then ASCII STL falls back to a collision OBJ or in-process conversion, before the result is supplied to MuJoCo through mjVFS. Each stage fails loudly rather than silently substituting a default.
   :width: 100%

   Every stage either passes the mesh through unchanged or fails loudly -- nothing is silently substituted, and the on-disk URDF and source mesh are never modified.

* ``file://`` and absolute paths are used as-is.
* ``package://<pkg>/...`` resolves via the ROS package share directory.
* Relative paths (e.g. ``meshes/collision/foo.obj``) are resolved against the
  URDF file's directory and are only legal for file-backed URDFs. Param-sourced
  URDF strings must use absolute, ``file://``, or ``package://`` mesh URIs.

Meshes are supplied to MuJoCo through ``mjVFS`` with basename keys while
``strippath`` remains enabled.

Geom groups
~~~~~~~~~~~

After parsing, robot geoms are assigned MuJoCo geom groups so collision
hulls don't dominate the viewer over visual meshes: geoms with
``contype == 0 && conaffinity == 0`` (visual) are put in **group 1** with
``contype``/``conaffinity`` forced to 0, and all other geoms (collision)
are put in **group 2** when the robot has visuals. When the robot has no
visual geoms, collision geoms use **group 1** so they remain visible under
default viewer flags.

The interactive viewer calls ``ApplyInteractiveViewerGeomDefaults`` after
``mjv_defaultOption`` and turns **geom group 2 off** by default, hiding
description collision hulls while keeping visual meshes visible. Users can
re-enable group 2 in the viewer UI.

Text inject before convert
--------------------------

A linked downstream shared library may register URDF and/or SRDF text-rewrite
handlers at process load (``mujoco_nexus::RegisterUrdfInjectHandler`` /
``RegisterSrdfInjectHandler`` in
``mujoco_nexus/include/mujoco_nexus/description_text_inject.hpp``). On the Studio
host those chains run on the resolved description text **before** convert.
Handlers run in registration order. An empty registry leaves the text unchanged.
A throwing handler aborts the load. Topic vs file resolution for each of URDF and
SRDF is independent; see the Description Bundle section in
:doc:`../../ros_api/mujoco_server_options/mujoco_server_options`.

Resolved description for plugins
--------------------------------

A plugin reads the description its model was converted from through
``ServerContext::description()``. It returns a
``std::shared_ptr<const mujoco_nexus::DescriptionSnapshot>`` holding the URDF text,
the optional SRDF text (both **after** the inject handlers above), and the
``attach_prefix`` the conversion applied. It is null when the model is not from a
description bundle (plain MJCF) at session start.

The snapshot is available from the plugin's ``Load`` on, needs no lock, and can be
read from any thread. It is taken from the texts handed to the converter, so a
robot-cache hit exposes the same texts as a miss. Core does not parse the texts;
a plugin reads its own tags (for example its ``extended_params`` children) from
them. The snapshot is not refreshed by **Reload world** or a SpecEditor
recompile: both keep the robot the session already converted.

The snapshot belongs to the description the session started with. It is not cleared
when a viewer later loads a different model by hand (for example an MJCF file), so
``description()`` can keep describing the startup robot while the live model is
another one. A plugin that depends on it must also check the model, for example its
joint names, before trusting the snapshot.

Extended Params handlers run only while the robot is converted, so a robot-cache
hit skips them (the Studio host passes no ``ConverterExtensionContext``). A plugin
must not rely on them having run; read ``ServerContext::description()`` instead.

Extended Params
---------------

Extended Params is a generic, public SRDF extension carrying per-joint
physical characterization. See ``docs/GLOSSARY.md``'s "Extended Params"
glossary entry for the one-paragraph definition; this page describes the
canonical ``mujoco_nexus::ParseSrdfExtensions`` path
(``mujoco_nexus/include/mujoco_nexus/extended_params.hpp``,
``mujoco_ros/src/extended_params.cpp``).

Document shape
--------------

.. code-block:: xml

   <robot name="<robot name>">
     <extended_params name="<joint name, matching the URDF joint name exactly>">
       <mujoco_actuator kp="..." kv="..." armature="..."/>
       <mujoco_gravcomp value="..."/>
       <vendor_tag vendor_attribute="..."/>
     </extended_params>
     <!-- repeat <extended_params> per joint -->
   </robot>

SRDF supplied through ``srdf.path`` (or the equivalent SRDF argument) is
the only supported input for Extended Params. A standalone
``<extended_params>`` XML document is not accepted -- put ``<extended_params>``
entries directly in the robot's SRDF.

Core parses only two built-in child elements:

* ``mujoco_actuator``: optional, independently validated ``kp``, ``kv``, and
  ``armature`` overrides for generated actuators. Each value must be finite
  and non-negative.
* ``mujoco_gravcomp``: required ``value`` attribute. The value must be finite and is
  applied to the joint's parent body.

All other child elements are custom tags. Core preserves their XML and sends
each tag to a handler registered with
``mujoco_nexus::RegisterExtendedParamsHandler``. A handler receives the joint
name, tag name, XML element, and a pass-through
``ConverterExtensionContext``. Core does not validate custom-tag attributes or
interpret their values. If no handler is registered, core warns and skips the
tag. This allows downstream packages to own schemas such as
``friction_parameters``, ``motor``, and ``compliance``.

Fields
------

Built-in ``mujoco_actuator`` values are stored in
``mujoco_nexus::ExtendedParamsByJoint``. Custom-tag fields are not part of the
core schema. The package that registers the handler defines, validates, and
consumes them.

What Extended Params does not do
--------------------------------

Built-in ``mujoco_actuator`` values are used during optional actuator generation.
Custom-tag values are passed to registered handlers through
``ConverterExtensionContext``. Core does not derive damping, friction, motor,
compliance, or other physical values from custom tags.

URDF joint friction
-------------------

A ``<joint>`` element may carry the ROS ``<friction>`` extension (``ds``,
``vd``, ``k1``, ``k2``, ``k3``). MuJoCo's URDF importer ignores that tag, so
the converter parses it itself (``mujoco_nexus::ParseUrdfJointFriction``) and
applies it to the joint's **child link** geoms
(``mujoco_nexus::ApplyUrdfJointFriction``):

* ``ds`` (dry friction coefficient) scales MuJoCo's conventional
  slide/spin/roll ratio: ``fric = [ds, ds*0.005, ds*0.0001]``.
* ``vd``/``k1``/``k2``/``k3`` are decay-rate/stiffness terms of the ROS
  bristle contact model. MuJoCo's friction cone has no analog for them, so
  they are ignored.
* A ``<friction>`` tag without a usable ``ds`` is warned and skipped; the
  geoms keep MuJoCo's default ``1 0.005 0.0001``.

This is distinct from the ``friction_parameters`` Extended Params tag (joint
dynamics), which core never parses. The runtime ``SetGeomProperties`` service
still overrides these values, since it writes after load.

Actuator generation
--------------------

When a URDF handed to the converter contains a ``<ros2_control>`` block (standard ROS 2 syntax --
``<joint name="..."><command_interface name="position|velocity|effort"/></joint>``), the converter
can generate one native MuJoCo ``<actuator>`` per ``(joint, command_interface)`` pair, **before**
``mj_compile()``. This is opt-in: set ``description.generate_actuators:=true`` (default ``false``)
on the description-bundle params, or pass ``generate_actuators=true`` directly to
``ConvertDescription``/``SaveDescriptionToTempMjb``/``load_model_from_description``.

**Why opt-in:** ``mujoco_ros_control`` already dispatches control commands through its own
``ros2_control``-driven Actuator-Routing/Generalized-Force-Fallback split and does not need native
actuators to function. Auto-generating them unconditionally would silently change the physical
behavior of every existing ``mujoco_ros_control`` deployment (its qfrc-fallback path defers
entirely to whichever actuator gains exist, once one exists for a joint). Only callers that
structurally need native actuators should set this ``true``.

**Naming:** ``<joint_name>_act_pos`` / ``_act_vel`` / ``_act_eff`` -- this matches
``mujoco_ros_control``'s existing, already-shipped actuator lookup convention exactly, so it picks
up generated actuators automatically with no changes on its side.

**Ranges:** ``ctrlrange``/``forcerange`` always come from the URDF's own ``<joint><limit .../>`` --
never invented. A joint requesting any command_interface with a missing ``<limit>``, or a
``<limit>`` missing the attribute that interface needs (``effort`` always; additionally
``lower``/``upper`` for ``position``, ``velocity`` for ``velocity``), is a hard error.

**Gains:** fixed, conservative, un-tuned-for-any-robot defaults (documented in
``description_converter.cpp``). Override per joint via a new optional Extended Params child
element:

.. code-block:: xml

   <robot name="<robot name>">
     <extended_params name="<joint name>">
       <mujoco_actuator kp="..." kv="..." armature="..."/> <!-- each attribute independently optional -->
     </extended_params>
   </robot>

``forcerange``/``ctrlrange`` are deliberately **not** overridable through this element -- they
always track the URDF's own ``<limit>``.

**Mimic joints:** a joint that is a URDF ``<mimic>`` follower and is also claimed by
``<ros2_control>`` is a hard error (it would fight the driver joint's actuator). From MuJoCo
3.13 the URDF parser emits the joint equality itself. The converter reuses that row, names it
``<follower>_mimic_eq``, writes the parsed offset and multiplier, and keeps the armature floor
on the follower. It throws if that native equality is missing or ambiguous.

**Attach prefix:** the compose-time body/joint/actuator name prefix (``ComposeOptions::prefix``,
``description.attach_prefix``) defaults to an empty string, not a hardcoded value -- a
single-robot bundle produces unprefixed names by default. Multi-robot callers needing distinct
namespacing pass an explicit prefix (e.g. ``"r0_"``/``"r1_"``).

**World frame:** the compose attach target (``ComposeOptions::world_frame``,
``description.world_frame``) defaults to ``spawn_frame``. When that frame or body is
missing, compose falls back to ``worldbody``. An empty ``world_frame`` attaches directly
to ``worldbody``. Launch args ``attach_prefix`` / ``world_frame`` forward only when
non-empty, so an empty launch arg keeps these defaults.

Model cache and Reload world
----------------------------

The converted robot is cached on disk by its own inputs only: the URDF, SRDF,
mesh files, and conversion options. The world MJCF named by ``modelfile`` is
not part of that key. A world edit therefore never forces the robot to be
converted again.

Startup and **Reload world** share one compose path. At startup, a cache miss
converts the robot and writes it to the cache; a hit loads the cached robot.
**Reload world** never converts: it needs the cached robot entry (under the
temp directory) to still exist and fails loud when it does not. Either way the
world is parsed fresh, the robot is attached into it, and the result is
compiled. Failure at any step keeps the prior model running.

Launches without a caller-supplied world still use a compiled default-world
model cached next to the robot entry, so an unchanged load skips compiling.
Reload world is only available for a session started from a description bundle
(``urdf_source`` set).

.. code-block:: text

   flowchart TD
     subgraph startup [Initial load]
       U[URDF/SRDF resolve + inject] --> C{Robot cache hit?}
       C -->|yes| R[Load robot mjSpec from cache]
       C -->|no| V[ConvertDescription]
       V --> W[Write robot-only cache]
       W --> R
       R --> P[Parse world modelfile]
       P --> A[ComposeIntoWorld]
       A --> M[Compile + load Studio]
     end

     subgraph reload [Reload world Active-only]
       RW[UI / ControlRequestReloadWorld] --> P2[Re-parse world]
       P2 --> A2[ComposeIntoWorld with cached robot]
       A2 --> S[Compile + SpecEditor-style migrate]
       S -->|ok| Swap[Install new model]
       S -->|fail| Keep[Keep prior model + error]
     end

The diagram is the Mermaid flowchart source. Sphinx here has no Mermaid
extension, so it is shown as a literal block.

Reload world re-reads only the world file. It does not re-resolve the URDF or
SRDF topics and does not re-run inject handlers. It reuses the robot that the
session already converted at startup, so a topic-sourced robot description is
not fetched again.
