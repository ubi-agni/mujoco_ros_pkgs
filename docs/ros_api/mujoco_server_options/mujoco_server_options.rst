Server Launch Options
=====================

The ROS 1 server is launched with ``mujoco_ros/launch/launch_server.launch``:

.. code-block:: bash

   roslaunch mujoco_ros launch_server.launch use_sim_time:=true

Required Argument
-----------------

``use_sim_time``
  Required on ROS 1. Sets ``/use_sim_time``. Use ``true`` for fully simulated
  systems so in-process ``ros::Time::now()`` follows the simulation push.
  Use ``false`` only when another clock source owns ROS time.

  On ROS 2 the same launch argument still sets the parameter for other nodes
  and for ``/clock`` consumers. The MuJoCo **server node itself** forces
  ``use_sim_time=false`` and drives its clock from simulation via an rcl
  ros-time override. See :ref:`ros2-use-sim-time-override` below.

Runtime Arguments
-----------------

``ns``
  Optional namespace passed to the server.

``unpause``
  Starts physics immediately when ``true``. Defaults to ``false``.

``headless``
  Disables the interactive GUI when ``true``. Offscreen rendering can still be enabled. Defaults to ``false``.

``render_offscreen``
  Allocates offscreen camera rendering resources when ``true``. Camera streams are still lazy and render only while subscribed. Defaults to ``true``.

``no_render``
  Shorthand for ``headless:=true`` and ``render_offscreen:=false``. Use this for compute-only server runs. Defaults to ``false``.

``modelfile``
  MuJoCo XML or MJB file. Defaults to empty (no implicit ``pendulum_world.xml``).

  **Without a description bundle** (``urdf_source`` unset): ``modelfile`` is the
  full model to load. An empty value starts an empty simulation with a warning;
  set a path such as ``$(find mujoco_ros)/assets/pendulum_world.xml`` for a
  complete robot-and-world model.

  **With a description bundle** (``urdf_source`` set): ``modelfile`` is the
  world MJCF to compose the URDF robot into. An empty value uses the built-in
  ``default_world.xml`` (checker ground plane, light, spawn frame). SRDF and
  Extended Params launch args remain optional. Studio **Reload world** re-reads
  this file on each use; the robot is not converted again (see
  :doc:`../../concepts/robot_description/robot_description`).

``wait_for_xml``
  Waits for model XML on the parameter server instead of immediately loading a file path. Defaults to ``false``.

Description Bundle Arguments
----------------------------

Optional overrides that load the model from a URDF description bundle instead
of a standalone ``modelfile``. The bundle activates when ``urdf_source`` is set;
SRDF args are optional (URDF-only bundles are valid). When active, the server
reads bundle params (``urdf.*`` / ``srdf.*``),
converts the URDF (and optional SRDF / Extended Params), and composes the robot
into the world given by ``modelfile`` (empty ``modelfile`` → built-in
``default_world.xml``).

``urdf_source``
  URDF source kind: ``file`` or ``topic``. Empty skips the description bundle.

``urdf_path``
  URDF file path when ``urdf_source:=file``.

``urdf_topic``
  Topic publishing the URDF as a latched ``std_msgs/String`` when
  ``urdf_source:=topic`` (e.g. ``/robot_description``).
  The publisher must use ``transient_local`` durability (ROS 2) / ``latch=true``
  (ROS 1) -- a non-latched publisher is not readable through this path. If
  unset, the server defaults to ``robot_description``.

``srdf_source``
  Optional. SRDF source kind: ``file`` or ``topic``.

``srdf_path``
  SRDF file path when ``srdf_source:=file``.

``srdf_topic``
  Topic publishing the SRDF as a latched ``std_msgs/String`` when
  ``srdf_source:=topic``. Same latching requirement as ``urdf_topic``. If
  unset, the server defaults to ``robot_description_semantic``.

``convert_ascii_stl``
  Optional. Sets ``description.convert_ascii_stl`` to ``true`` or ``false``.
  When ``true``, ASCII visual/collision STLs are converted to binary under
  ``/tmp/mujoco_ros_stl_cache/`` (package files are never modified). When
  unset/empty (default), conversion is off and ASCII STLs use the collision
  OBJ fallback (``<stem>.obj`` / ``<stem>_convex_hull.obj``) or fail with a
  hint naming this option.

``generate_actuators``
  Optional. Sets ``description.generate_actuators`` to ``true`` or ``false``.
  When ``true``, the description converter adds native MuJoCo actuators from
  ``ros2_control`` command interfaces. Empty keeps the server default
  (``false``).

``base_mode``
  Optional. Sets ``description.base_mode`` to ``auto``, ``fixed``, or
  ``free``. Empty keeps the server default (``auto``).

``attach_prefix``
  Optional. Sets ``description.attach_prefix`` (compose-time body/joint/
  actuator name prefix). Empty keeps the server default (no prefix).

``world_frame``
  Optional. Sets ``description.world_frame``: the world MJCF frame or body
  the robot attaches under. Empty launch arg keeps the server default
  (``spawn_frame``). Pass a frame/body name to override.

Example (URDF-only, default world)::

   roslaunch mujoco_ros launch_server.launch use_sim_time:=true \\
     urdf_source:=file urdf_path:=/path/to/robot.urdf

Example (URDF + SRDF + custom world)::

   roslaunch mujoco_ros launch_server.launch use_sim_time:=true \\
     urdf_source:=file urdf_path:=/path/to/robot.urdf \\
     srdf_source:=file srdf_path:=/path/to/robot.srdf \\
     modelfile:=/path/to/my_world.xml

Example (ASCII STL convert on)::

   roslaunch mujoco_ros launch_server.launch use_sim_time:=true \\
     urdf_source:=file urdf_path:=/path/to/robot.urdf \\
     convert_ascii_stl:=true

Example (actuators + fixed base)::

   roslaunch mujoco_ros launch_server.launch use_sim_time:=true \\
     urdf_source:=file urdf_path:=/path/to/robot.urdf \\
     generate_actuators:=true base_mode:=fixed

Example (attach under a named world frame with a prefix)::

   roslaunch mujoco_ros launch_server.launch use_sim_time:=true \\
     urdf_source:=file urdf_path:=/path/to/robot.urdf \\
     modelfile:=/path/to/my_world.xml \\
     attach_prefix:=r0_ world_frame:=table_mount

Studio description load flow
^^^^^^^^^^^^^^^^^^^^^^^^^^^^

On the Studio host, a description bundle is prepared before PluginHost runs.
URDF and SRDF sources are independent: each may be ``file`` or ``topic``, and
mixed combinations are allowed. SRDF may be absent.

Ordered steps (normative twin of the design diagram; Sphinx has no Mermaid
extension here):

1. **Process start / shared-library load** — a linked downstream ``.so`` may
   register URDF inject handlers, SRDF inject handlers, and Extended Params
   custom-tag handlers at dlopen (static init / ``Register*``), before any
   convert.
2. **Read params** — ``urdf.*`` / ``srdf.*`` (and related bundle args).
3. **Resolve sources** — for URDF (required when the bundle is active) and
   optional SRDF: read a file path, or wait for a latched ``std_msgs/String``
   (ROS 2: ``transient_local`` + reliable; ROS 1: latch) on the configured
   topic. Topic timeout or IO error **aborts** the initial load; there is no
   silent fallback to an empty or default description.
4. **Hook 1: text inject** — run the URDF inject chain on the resolved URDF
   text, then the SRDF inject chain when SRDF is present. Handlers run in
   registration order. An empty registry leaves the text unchanged. A throwing
   handler **aborts** the load before convert.
5. **Write temps** — post-inject text is written to temporary ``.urdf`` /
   ``.srdf`` paths. The convert cache key hashes those contents, so inject
   rewrites participate in the cache.
6. **Convert** — the robot is converted from the temp paths only on a cache
   miss. The robot cache key covers the URDF, SRDF, mesh, and conversion
   inputs, not the world. On a hit the cached robot is loaded instead. Either
   way the world from ``modelfile`` is parsed and the robot is composed into
   it (ROS-free convert still sees file paths only).
7. **Hook 2: tag conversion** — during convert, Extended Params custom tags
   dispatch through the global registry
   (``RegisterExtendedParamsHandler``). Unregistered custom tags are warned
   and skipped (they do not throw). Built-in tags stay core-owned; see
   :doc:`../../concepts/robot_description/robot_description`.
8. **Launch Studio** — then PluginHost ``CreateAdapters`` + ``Load(model)``.

After launch, Studio **Reload world** (Active viewer only) runs only the world
part of this flow again: it re-reads ``modelfile``, composes the already
converted robot, and loads the result. It does not re-resolve the URDF or SRDF
sources or re-run inject handlers. A failed
reload keeps the prior model running. See :doc:`../../architecture/overview/overview`.

Public APIs speak only of URDF/SRDF text inject and Extended Params custom
tags. Downstream packages own any vendor-specific rewrite or tag schema.

``realtime``
  Desired real-time factor. The Studio host paces the simulation from Studio's own speed setting, so values other than ``1.0`` are ignored with a warning. To run faster than real time or unbound, call the ROS ``set_rt_factor`` service or the Python ``set_rt_factor`` (``> 1`` is faster, ``0.0`` is unbound).

``num_sim_steps``
  Automatically exits after this many MuJoCo simulation steps. ``-1`` disables the limit.

``mujoco_threads``
  Deprecated. Number of worker threads for MuJoCo's internal engine threadpool
  (``mju_threadpool``). Maps to the node parameter ``num_mj_threads`` and seeds
  Studio's engine thread count at server start (overrides the Studio ini
  ``nthread``). The Active viewer can still change the count later in the Studio
  UI. The launch file defaults to ``1``. The request is capped at the number of
  hardware threads minus one. A pool is only created for values of ``2`` or more;
  ``1`` (the default) and lower run MuJoCo single-threaded without a pool. Values
  greater than ``1`` can increase CPU usage because MuJoCo worker threads
  busy-wait; see `google-deepmind/mujoco#2746
  <https://github.com/google-deepmind/mujoco/pull/2746>`_. Only the MuJoCo engine
  uses this pool: plugins such as the laser run serially.

``mujoco_plugin_config``
  YAML file loaded before the node starts. Use it to define ``MujocoPlugins`` and plugin-specific configuration.

``initial_joint_states``
  YAML file loaded into the server namespace. Defaults to ``$(find mujoco_ros)/config/initial_joint_states.yaml``.

Web Viewer
----------

The server can serve the stock MuJoCo Studio browser client from inside the
Studio host. It is off by default: a disabled listener binds no port and runs
no probe. It is configured with private parameters of the server node, read
once at startup. The launch files expose the ones you need most as launch
arguments: ``web_viewer``, ``web_viewer_port`` and ``web_viewer_allow_active``.

``web_viewer/enable`` (ROS 2: ``web_viewer.enable``)
  Starts the listener when ``true``. Defaults to ``false``.

``web_viewer/bind_address`` (ROS 2: ``web_viewer.bind_address``)
  IPv4 or IPv6 address to listen on. Defaults to ``127.0.0.1`` (loopback only).
  A non-loopback address logs a warning, because the viewer has no
  authentication and any browser that can reach it may take control of the
  simulation (see :ref:`web-viewer-network-exposure`).

``web_viewer/port`` (ROS 2: ``web_viewer.port``)
  TCP port in ``[0, 65535]``. Defaults to ``8080``. ``0`` picks a free port.
  Once bound, the server logs the address to open, for example
  ``Web viewer ready: open http://127.0.0.1:8080/ in a browser to watch the simulation``.
  A wildcard bind address (``0.0.0.0`` or ``::``) cannot be opened as such, so
  the logged address uses the hostname of the machine instead.

``web_viewer/allow_active`` (ROS 2: ``web_viewer.allow_active``)
  Whether a browser may take control of the simulation, that is, become the
  **Active** viewer. Defaults to ``true``. Set it to ``false`` (launch argument
  ``web_viewer_allow_active:=false``) to keep every browser view-only for pause,
  resume and speed. A value that is not a bool stops the server at startup.

``web_viewer/dist_dir`` (ROS 2: ``web_viewer.dist_dir``)
  Directory with the browser client (``index.html``, ``web_client.wasm``),
  served at ``/``. Defaults to the one from the pip package
  ``mujoco-studio-wasm``.

``web_viewer/assets_dir`` (ROS 2: ``web_viewer.assets_dir``)
  Directory with the Studio fonts, materials and image-based lighting that the
  client fetches from ``/assets/``. Defaults to the ``assets`` directory of the
  pip package ``mujoco-studio``.

A parameter of the wrong type or a port outside the range stops the server at
startup.

Enable it
^^^^^^^^^

1. Install the client files. Both packages must be exactly ``4.1.0``, the
   version the server is built against:

   .. code-block:: bash

      pip install mujoco-studio==4.1.0 mujoco-studio-wasm==4.1.0

   The client files come from ``mujoco-studio-wasm``. The browser assets come
   from ``mujoco-studio``. The server runs ``python3`` from ``PATH`` once at
   startup to find them. If you set both directory parameters, it runs no
   probe.

2. Start the server with the viewer enabled. With the launch files, pass
   ``web_viewer:=true``. Add ``web_viewer_port:=<port>`` to change the port
   (empty keeps the default, ``0`` picks a free one):

   .. code-block:: bash

      roslaunch mujoco_ros launch_server.launch use_sim_time:=false web_viewer:=true         # ROS 1
      ros2 launch mujoco_ros launch_server.launch.xml use_sim_time:=false web_viewer:=true   # ROS 2

   Without the launch files, set the parameter on the ``mujoco_server`` node.
   On ROS 1, add it to your launch file:

   .. code-block:: xml

      <param name="web_viewer/enable" value="true" />

   On ROS 2:

   .. code-block:: bash

      ros2 run mujoco_ros mujoco_server --ros-args -p web_viewer.enable:=true

3. Open the address from the ``Web viewer ready`` log line in a browser.

Startup fails if the client files are missing or are another version, if the
port is busy, or if the host MuJoCo library is not ``4.1.0`` (the version the
browser client embeds). An error in the web viewer while serving ends the
server with that error. Building the server needs Boost (Beast) and zlib.

What a browser can do
^^^^^^^^^^^^^^^^^^^^^

Every browser is a viewer with a role, **Active** or **Passive**, held by at most
one viewer at a time. By default a browser may become Active. With
``web_viewer_allow_active:=false`` every browser stays Passive.

* Every browser sees the simulation and has its own free camera. Up to eight
  browsers can watch next to the one that holds the UI.
* One browser holds the UI slot and sees Studio's UI. Other browsers view only.
  When the holder leaves, the slot is vacant, and a viewing browser can request
  it with the **Request control** button.
* **Who becomes Active.** On a server with no visible native window (headless,
  or a hidden window), the first browser that gets the UI slot becomes Active
  by itself. While a visible native window is open, it is the Active viewer and
  browsers start Passive. A vacant Active slot is only filled when a viewer asks
  for it with **Take control**; nobody is promoted when the Active viewer
  leaves.
* **Taking control from another viewer.** There is no control queue. The native
  window can take control from an Active browser. A browser cannot take control
  from the native window: the request is ignored. The server has one UI slot,
  and only the browser that holds it can be Active. Another browser can take
  control from it with **Force control**: the UI slot moves to that browser and
  the previous holder becomes a spectator. The native window taking control
  leaves the browser connected as Passive with its UI slot.
* A Passive UI holder can pause, resume and change the speed, and move its own
  free camera. It can not change the shared visualization settings: the Active
  viewer owns them, and the browser view follows the Active viewer. Passive
  viewers (the native window too) can not unload the model, change the thread count, write the keyframe index, open file
  dialogs, save the Studio config, or single-step while paused.
* An Active browser UI also shows the SpecEditor, the GuiPlugin windows (such as
  the Filament editor and the object launcher), and the Plugins menu. It can
  change the thread count, write the keyframe index, unload the model, and quit
  the server. A browser that loses control loses these at once.
* A browser that holds Active can push a body with the mouse (perturb), under the
  same Active lease as the native window. A Passive browser cannot. The
  visualization options and render flags a browser shows follow the Active
  viewer, so a Passive browser cannot change them.
* A browser never gets the picture-in-picture window, the graphics mode menu,
  host file dialogs, or the host's Studio config files (save, reset and the
  automatic save). Its display preferences stay in the browser. Active and
  Passive browsers can **Save Screenshot** of the local 3D canvas (on-page
  control or Ctrl+P). The host never opens a file dialog for that capture and
  never sends a still image to the browser.
* Only the Active UI holder can drop files on the page. The drop follows the
  stock viewer's rules: it picks the root model among ``.xml``, ``.urdf``,
  ``.mjb``, ``.mjz`` and ``.zip`` files, and the server loads it as a hand-load.
  A dropped ``.urdf`` is converted and composed into the built-in default world,
  with its SRDF taken from the same drop (``<stem>.srdf``, or the only ``.srdf``).
  A drop with no loadable model, or with an unsafe file name, is refused with
  WebSocket close code 1008 and loads nothing. The server checks each file as
  it arrives: names are limited to 4096 bytes and a drop to 4096 files (1008).
  A drop is limited to 64 MiB per file and 256 MiB in total, counting names and
  length prefixes (close code 1009). Only the Active UI holder's drop socket may
  send messages above 4 KiB. A model that fails to load is reported in the
  server log and the previous model stays; the files of the two newest drops
  are kept so that it can reload. A saved XML of a dropped URDF still points at
  the server's temporary mesh paths.
* **Save XML** and **Save MJB** in the File menu of the Active browser UI
  download the model through the browser (``/download``). The server never opens
  a dialog on the host. A model loaded as MJB has no source spec, so only
  **Save MJB** works for it. The browser opens the download in a new tab, so a
  popup blocker can stop it: allow popups for the page.
* Opening a URDF or SRDF from a topic is not a browser action. Use the
  description-bundle parameters (``urdf_source:=topic``) and the Control API
  *Reload world* for that.

.. _web-viewer-network-exposure:

Network exposure
^^^^^^^^^^^^^^^^

The listener has no authentication, no token and no allow-list. Whoever can
reach the port can watch the simulation and, unless you set
``web_viewer_allow_active:=false``, can take control of it: edit the model,
send files that the server loads, change simulation settings and quit the
server. Treat network access to the port as trust in that person. The
default bind address is loopback (``127.0.0.1``), which only local processes can
reach. Binding a non-loopback address is your responsibility and logs a
warning. Keep it on loopback and reach it with an SSH tunnel:

.. code-block:: bash

   ssh -L 8080:127.0.0.1:8080 user@robot-host

Then open ``http://127.0.0.1:8080/`` on your machine.

The listener refuses a WebSocket upgrade whose ``Origin`` host and port differ
from its ``Host`` header, with HTTP 403. This keeps web pages from other sites
off ``/state`` and ``/ui``. HTTP responses carry no CORS header
(``Access-Control-Allow-Origin``), so pages from other sites cannot read the
model either; the browser client loads everything from the same origin.
``ssh -L`` keeps the ``Host`` header, so it works.
A reverse proxy that rewrites ``Host`` breaks ``/state`` and ``/ui``: configure
it to pass the original ``Host`` through.

Limits
^^^^^^

* A browser that does not read fast enough is closed when more than 16 MiB of
  output wait for it (WebSocket close code 1008).
* Close codes the browser client understands: 4001 (the UI slot is taken, or no
  UI is available), 4002 (the session is full), 4003 (inactive), 4004 (drop
  refused: the viewer is not the Active UI holder). 1011 reports an internal
  error.
* At most 256 connections are open at once.

Access Control and Logging
--------------------------

MuJoCo's own warnings and errors are routed through the ROS logger (``[MuJoCo]`` prefix) via ``mju_setLogHandler``. After logging a MuJoCo error the server exits, as with MuJoCo's default handler.

Interactive viewer **Save XML** (and the shared ``SaveModelXml`` helper) surface ``mj_saveLastXML`` failures in the ROS error log and in the viewer's bottom notice. Those failures do not go through ``mju_error``, so they do not exit the process.

``eval_mode``
  Enables evaluation restrictions. Mutating service calls require a matching ``admin_hash``, and the sensors plugin suppresses ground-truth topics.
  Defaults to ``false``.

``admin_hash``
  Hash required by protected service calls while ``eval_mode`` is enabled.

``verbose``
  Loads the configured ROS console file and enables more detailed logs.
  Defaults to ``false``.

``console_config_file``
  ROS console configuration used when ``verbose`` is true. Defaults to ``$(find mujoco_ros)/config/rosconsole.config``.

Developer Arguments
-------------------

``debug``
  Runs the server under ``gdb --args``.

``debug_server``
  Runs the server under ``gdbserver localhost:1234``. This overrides normal debug mode.

``valgrind``
  Runs the server under ``valgrind``. Do not combine this with ``debug``.

``valgrind_args``
  Extra arguments passed to valgrind.

``profile``
  Sets ``CPUPROFILE=/tmp/profile.out`` for profiler-enabled builds.

ROS 2 Launch Differences
------------------------

The ``hybrid-devel`` branch provides ROS 2 launch files at:

* ``mujoco_ros/launch/ros2/launch/launch_server.launch.xml``
* ``mujoco_ros/launch/ros2/launch/launch_server.launch.py``

Both mirror the ROS 1 arguments (including the description-bundle overrides)
but use ROS 2 launch syntax, ``$(find-pkg-share ...)`` / ``get_package_share_directory``
paths, ``exec=`` instead of ``type=``, ROS 2 log-level arguments, and
``<param from=...>`` / ``ParameterFile`` for YAML loading.
They also add ``gdb_term_cmd`` for opening gdb in a terminal.

.. _ros2-use-sim-time-override:

ROS 2 server ``use_sim_time`` workaround
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Keep ``use_sim_time:=true`` in launch for the rest of the graph. Other nodes
should still follow ``/clock``.

The MuJoCo server node does **not** follow ``/clock`` for its own
``node->now()``. With ``use_sim_time=true``, rclcpp's ``TimeSource`` attaches
to ``/clock`` and can overwrite a late sample onto the node clock. That fights
the per-step ``rcl_set_ros_time_override`` push from ``data->time``.

Workaround (by design):

* The server forces ``use_sim_time=false`` on its own node (launch/CLI values
  for this node are superseded; a WARN is logged at startup).
* Its clock is sim-driven through the rcl ros-time override each physics step.
* ``/clock`` is still published every step for other processes.
* If something sets ``use_sim_time=true`` on the server at runtime, the node
  logs an ERROR and reverts the parameter.
