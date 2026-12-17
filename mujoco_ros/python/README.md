# Python Bindings

The `mujoco_nexus` Python bindings (ROS flavor in `mujoco_nexus.ros`) run a Studio-hosted Simulation Server inside
the Python process. MuJoCo Studio owns the model, the physics loop and the
window; the Middleware Core adds ROS, plugins and Runtime Options. `MujocoEnv`
attaches to both and owns neither a model nor a physics loop. The full
reference lives in `docs/python_bindings/python_bindings.rst`.

## Build Dependencies

The bindings are built as part of the `mujoco_ros` package with
`BUILD_PYTHON_BINDINGS=ON`. They run on the Studio host, which every
`mujoco_ros` build includes.

- ROS 1: `py_binding_tools` and `pybind11_catkin`
- ROS 2: `py_binding_tools`, `ament_cmake_python`, and `pybind11_vendor`

Headless Studio and offscreen rendering need no X display; they need a Vulkan
loader and driver (for example `libvulkan1` and `mesa-vulkan-drivers`). A visible
Studio window needs a display. Studio stores its settings in `$HOME/.mujoco.ini`.

## Minimal Usage

```python
from pathlib import Path

from mujoco_nexus.ros import MujocoEnv

with MujocoEnv(model_path=Path("/path/to/model.xml")) as env:
    env.step(100)
    print(env.sim_info.model_valid)
```

The constructor returns once the model is operational and starts paused
(`unpause=True` starts running). The model is fixed for the env's lifetime.
Only one `MujocoEnv` may run per process at a time; shut it down before
constructing the next one. Startup problems raise before the constructor
returns, and calls after `shutdown()` raise `RuntimeError`.

For ROS 1, the Python helper sets `/use_sim_time=true` before starting the
server by default. Pass `MujocoEnv(use_sim_time=False)` only when a standalone
script intentionally wants wall-clock ROS time.

## URDF/SRDF Descriptions

```python
from mujoco_nexus.ros import MujocoEnv

with MujocoEnv.from_description(
    urdf_path="/absolute/path/to/robot.urdf",
    srdf_path="/absolute/path/to/robot.srdf",
) as env:
    env.step(1)
```

Studio compiles the initial model from the files with a fixed base. Pass `""`
for `srdf_path` when there is no SRDF. `MujocoEnv.from_description_topic(...)`
reads the descriptions from latched `std_msgs/String` topics instead.

## ROS 1 Core Ownership

`MujocoEnv` does not silently start or stop a ROS 1 master by default.
Launch-managed usage, such as `rostest`, relies on the launch system's master.
Standalone scripts can start `roscore` themselves or use the explicit managed
context:

```python
from mujoco_nexus.ros import MujocoEnv, RosCore

with RosCore(managed=True):
    with MujocoEnv(model_path="/path/to/model.xml") as env:
        env.step(1)
```

`MujocoEnv(manage_ros_core=True)` starts a private `roscore` only if no master
is reachable and shuts down only the process it started.

## Parameters

Plugin configuration and server parameters are supplied at construction with
`config_files=[...]`, `parameters={...}` and `plugin_config=[...]`, merged in
that order. On ROS 1 they are set on the parameter server and removed again at
shutdown. On ROS 2 they become the server's parameter file; the env starts and
shuts down its own `rclcpp` context, so each env in a process gets its own
parameters.

## Supported API

- Control: `pause()`, `unpause()`, `toggle_paused()`, `is_running`, and
  `step()` (blocking, releases the GIL; refused at once while `lock()` is held).
- Reset/reload: `reset()`, `reload()`, and `reload_world()` through the Control
  API. `reload_world()` on a non-description-bundle model falls back to a stock
  reload with a warning.
- Settings: `set_rt_factor()` (multiple of real time; above 1.0 runs faster, 0.0 is unbound; negative values raise),
  `get_gravity()`, `set_gravity()`, and the live `settings` view (`running`,
  `rt_factor`, `gravity` writable; `eval_mode` read-only).
- Attach/Detach: `attach_from_string()`, `attach_from_path()`,
  `attach_from_spec()` (a `mujoco.MjSpec`; Studio attaches a copy) and
  `detach_body()`. Each takes an optional `admin_hash`; refusals and failures
  raise `RuntimeError` and keep the running model.
- Runtime Options: `runtime_options`, `apply_runtime_options()`, and the
  enable/disable flag helpers. Rejected patches raise `ValueError`.
- Inspection: `sim_info`, `model_valid`, `plugins`, `plugin_names`,
  `plugin_stats`, `sensors`, and `handle_namespace`.

Showing Studio's window with `headless=False` replaces the former Python
viewer. The owner-only surfaces (`load_*`, `attach_viewer()`,
`mujoco_nexus.ros.viewer.launch*()`) raise `NotImplementedError`. `env.model` and
`env.data` are live views of Studio's model and data: each access
reads the current Model Generation, so the same view objects survive recompiles
and attaches. Each read takes the physics hold and returns a detached, read-only
copy of that field. Stores raise unless they run inside `with env.lock():` or
`with env.batch_edit():`.

- `lock()` holds Studio's physics thread for the whole body (time does not
  advance, no model swap) and applies each whole-attribute assignment
  (`env.data.qpos = values`) on the physics thread at once. Model edits stay
  pending until a recompile (attach/detach/`reload_world()`). Other Control API
  calls and Studio's window wait while the lock is held, and fail with a timeout
  after 2 s, so keep the body short.
- `batch_edit()` does not hold physics. It stages `env.data` writes, applies them
  together on a clean exit, and refuses model edits (use `lock()`). It cannot nest
  or mix with `lock()`.

Values need the field's exact shape and finite numbers; sizes, counters, solver
arena arrays, `model.opt`, and `model.stat` are not writable (`opt` goes through
`apply_runtime_options`). Reads inside `lock()` are coherent: `model.nq` and
`len(data.qpos)` agree.

Not exposed yet: names and named accessors (`model.body("x")`), `model.vis`, and
the `contact`, `solver`, `warning` and `timer` fields of `env.data` (`contact`
raises `NotImplementedError`). Outside `lock()` every read is its own snapshot, so reads of
different attributes are not coherent across a recompile: after an attach,
`model.nq` and `len(data.qpos)` can come from different Model Generations.
`env.binding.model_generation` changes on every install; compare it before and
after a multi-field read to detect a straddle.
Operational-status waits, `render_backpressure_policy`, `python_reload_service`,
`busywait` and the `mujoco_ros.rendering` camera helpers are removed.

## Plugins

`env.plugins` returns generic plugin handles with name, type, load/reset
timing, and callback timing EMAs. A handle kept after `shutdown()` raises
`RuntimeError` instead of returning stale state.

Downstream packages can provide richer Python plugin wrappers by calling
`mujoco_nexus.ros.plugins.register_plugin_binding()` when imported, or through Python
entry points in the `mujoco_nexus.ros.plugins` group. Entry point names may match the
plugin type suffix, the full plugin type with non-identifier characters
sanitized, or the plugin instance name. Loaded objects can be a callable wrapper
class, or expose `bind(plugin)` / `from_mujoco_plugin(plugin)`.

```python
# setup.py / setup.cfg equivalent
entry_points={
    "mujoco_nexus.ros.plugins": [
        "MyPlugin = my_package.my_plugin:MyPlugin",
    ],
}
```

The hybrid plugin packages register specialized wrappers when imported:

- `mujoco_ros_sensors.MujocoRosSensorsPlugin`
- `mujoco_ros_laser.LaserPlugin`
- `mujoco_ros_mocap.MocapPlugin`
- `mujoco_ros_control.MujocoRosControlPlugin`

A complete example lives at
`docs/python_bindings/examples/core_plugin_example.py`.
