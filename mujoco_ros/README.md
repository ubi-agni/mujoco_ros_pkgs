# MuJoCo ROS

`mujoco_ros` is the shared simulator core for the hybrid ROS 1 / ROS 2
package set. Most MuJoCo behavior lives here, while ROS-version-specific API
glue lives under `src/ros_one` and `src/ros_two`.

The full documentation is available at
[ubi-agni.github.io/mujoco_ros_pkgs](https://ubi-agni.github.io/mujoco_ros_pkgs/).

## Core Runtime

Production physics is owned by the MuJoCo Studio App. This package provides the
Simulation Middleware that reacts to Studio: clock publishing, plugin loading,
Runtime Options, offscreen camera consumers, and the ROS services and actions
used to control a simulation. The legacy C++ `MujocoEnv` owner no longer exists;
extension e2e suites run against the Studio host in-process.

Initial load can use a description bundle (`urdf_source` / `srdf_source` as
`file` or `topic`, mixed OK). Downstream libraries may register URDF/SRDF text
inject handlers before convert. See the Sphinx Description Bundle and Robot
Description pages.

ROS 1 `dynamic_reconfigure` / ROS 2 `ros2 param set` for `SimParams` are not
wired on the Studio host yet (see roadmap `studio-simparams-reconfigure-restore`).
Use ROS services and Runtime Options until that restore lands.

Runtime Options use one transaction boundary shared by ROS and Python. Field
names match `RuntimeOptionsSnapshot` (integrator, solver, timestep,
iterations, gravity, solimp, disable/enable flags, and related arrays). A
rejected patch leaves every effective field unchanged and does not advance the
Options Epoch. During the Loading Window, reads and writes reject with
`Runtime Options unavailable during Loading Window`. Python exposes
`env.runtime_options` and `env.apply_runtime_options(dict)`; validation failures
raise `ValueError` with `field + ": " + message`.

On the ROS 2 Studio host, plugins that create additional lifecycle nodes can
register them with the server executor. Top-level plugins are registered
automatically.

## Python Bindings

The Python bindings run a Studio-hosted Simulation Server in-process. Studio
owns the model, the physics loop, and the window. The Python `MujocoEnv` class
(and its `_mujoco_nexus_ros` extension, imported as `mujoco_nexus.ros`) attaches to that host; it does not own a model or a physics
loop. `env.model` / `env.data` are live write-gated views (reads copy under a
short physics hold; stores need `lock()` or `batch_edit()`). `reset()`,
`reload()`, and `reload_world()` go through the Control API. Owner-only
surfaces such as `load_*`, the old viewer helpers, and `mujoco_ros.rendering`
still raise `NotImplementedError`. For details, see
[python/README.md](python/README.md) and the Sphinx Python binding docs.

## Plugins

Plugins extend the Simulation Middleware on the Studio host. After Studio has
an operational model, each configured plugin is instantiated with a
`ServerContext` and its configuration. The plugin `Load()` method then receives
the current `mjModel` and `mjData`.

Each loaded plugin belongs to one **Plugin Generation** — the complete adapter
set for one Simulation Model and runtime data pair. Reload replaces the
generation; callbacks and handles do not cross the boundary. Python plugin
objects reacquire the host on every access and reject stale handles explicitly.

Plugins may implement control, passive, render, reset, and last-stage
callbacks. A plugin should not override MuJoCo's global callback functions
directly; the host owns those callbacks and dispatches to loaded plugin
instances.

## Initial Joint States

Initial joint positions and velocities can be set with ROS parameters. Values
are fetched and applied when a world model is loaded, reset, or reloaded.

For each joint, provide values for all degrees of freedom as a single string so
both ROS parameter systems preserve the intended type:

```yaml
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
```

## Camera Streams

Camera streams are implemented in the core package. Each camera in the MuJoCo
model can publish RGB, depth, and segmentation streams.

By default, a named model camera publishes an RGB stream at 15 Hz. Parameters
under `cam_config/CAMERA_NAME/` can override stream type, frequency, size, and
topic names:

```yaml
cam_config:
  workspace_cam:
    stream_type: 3
    frequency: 10
  workspace_cam2:
    stream_type: 5
    use_segid: false
```

Offscreen rendering is demand-driven. ROS subscriber demand and Python camera
demand are tracked independently. A capture selected by both paths is produced
once by `RenderCore` and is then consumed by both ROS and Python.

## Offscreen RenderCore

Offscreen graphics execution lives in the standalone `mujoco_ros_render_core`
library. It links only `mujoco::mujoco` and the selected offscreen graphics
target (EGL, OSMesa, or none). Visible GLFW remains outside this target. Select
visible GLFW GUI with `WITH_GUI=ON` or `WITH_GUI=OFF`, and select the offscreen
backend with `OFFSCREEN_BACKEND` (`ANY`, `EGL`, `OSMESA`, or `DISABLE`). GLFW
is not a supported offscreen backend.

The Frame Boundary inside RenderCore owns bounded frame-slot and byte budgets.
When configured camera history or byte demand exceeds those budgets, model setup
fails loudly with an explicit error rather than silently truncating history or
returning empty frames.

At runtime, slot or generation-capacity exhaustion is reported through explicit
non-terminal `FrameStatusCode` values such as `kFrameSlotsExhausted` and
`kGenerationCapacityExhausted`, not collapsed into `kTerminalError`. Backend
initialization failures, disabled-backend captures, and other context-integrity
loss (`kTerminalError`, `kBackendFailure`, `kBackendUnavailable`) are terminal:
consumers observe explicit frame status instead of blank images.

On the Studio host, offscreen submit waits for the in-flight render turn: at
most one turn runs, a due capture is never dropped, and
`render_backpressure_policy` does not choose that behavior. No host reads that
setting now: only the removed test-only `MujocoEnv` path did.
