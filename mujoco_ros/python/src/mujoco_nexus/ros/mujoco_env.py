"""Python handle on a MuJoCo ROS Simulation Server hosted by MuJoCo Studio inside this process.

Studio owns model, data and stepping and runs on a worker thread; MujocoEnv drives it through the Simulation
Middleware Core. The model is fixed at construction: pass ``model_path`` or use ``from_description*``.
"""

from pathlib import Path
import copy
import os
import sys
import tempfile
import time

from _mujoco_nexus_ros import _StudioHost
from _mujoco_nexus_ros import __mujoco_version__
from _mujoco_nexus_ros import __ros_version__

from .ros_context import RosCore
from .ros_context import ensure_ros_initialized
from .plugins import bind_plugin

import mujoco

if mujoco.__version__ != __mujoco_version__:
    raise Exception(
        f"mujoco_nexus ({__mujoco_version__}) and mujoco (python module: {mujoco.__version__}) version mismatch!"
    )


def _is_ros1():
    # Compile-time ROS version of the _mujoco_nexus_ros binding is the source of truth.
    return __ros_version__ == 1


# Loggers touched by verbose=True. Core entries mirror launch_server.launch.py/.xml;
# the plugin-package entries target the plugins directly, at package granularity
# (ROS 1 rosconsole loggers are log4cxx-hierarchical, so "ros.<pkg>" also covers any
# NAMED sub-loggers a plugin uses internally, e.g. mujoco_ros_sensors' "sensors").
# Deliberately excludes generic pluginlib/class_loader loggers -- they only log
# load/unload noise, not anything plugin-specific.
_DEFAULT_VERBOSE_LOGGERS_ROS2 = {
    "mujoco_server": "debug",
    "mujoco_ros_plugin_loader": "debug",
    "mujoco_ros_control": "debug",
    "sensors": "debug",
    "lasers": "debug",
}
_DEFAULT_VERBOSE_LOGGERS_ROS1 = {
    "ros.mujoco_ros": "debug",
    "ros.mujoco_ros_control": "debug",
    "ros.mujoco_ros_sensors": "debug",
    "ros.mujoco_ros_laser": "debug",
    "ros.mujoco_ros_mocap": "debug",
}

_SERVER_NODE = "mujoco_server"


def _resolve_log_levels(verbose, log_levels):
    defaults = _DEFAULT_VERBOSE_LOGGERS_ROS1 if _is_ros1() else _DEFAULT_VERBOSE_LOGGERS_ROS2
    resolved = dict(defaults) if verbose else {}
    resolved.update(log_levels or {})
    return resolved


def _apply_ros2_log_levels(log_levels):
    # rclcpp reads --log-level only at init, which _StudioHost runs on sys.argv.
    if not log_levels:
        return
    if "--ros-args" not in sys.argv:
        sys.argv.append("--ros-args")
    for name, level in log_levels.items():
        sys.argv.extend(["--log-level", f"{name}:={level}"])


def _apply_ros1_log_levels(log_levels):
    # roscpp has no --log-level CLI equivalent, so loggers are reconfigured after roscpp is initialized.
    if not log_levels:
        return
    from _mujoco_nexus_ros import set_ros1_logger_level

    for name, level in log_levels.items():
        set_ros1_logger_level(name, level)


def _deep_merge(base, update):
    result = copy.deepcopy(base)
    for key, value in update.items():
        if isinstance(value, dict) and isinstance(result.get(key), dict):
            result[key] = _deep_merge(result[key], value)
        else:
            result[key] = copy.deepcopy(value)
    return result


def _load_yaml_file(path):
    import yaml

    with open(path, "r", encoding="utf-8") as stream:
        return yaml.safe_load(stream) or {}


def _ros2_plugin_config(plugin_config):
    if plugin_config is None:
        return {}
    if isinstance(plugin_config, dict):
        return plugin_config

    ros_parameters = {}
    plugin_nodes = {}
    plugin_names = []
    for index, plugin in enumerate(plugin_config):
        plugin_name = plugin.get("name", f"python_plugin_{index}")
        plugin_names.append(plugin_name)
        ros_parameters[f"MujocoPlugins.{plugin_name}.type"] = plugin["type"]
        plugin_params = {
            key: value for key, value in plugin.items() if key not in ("name", "type")
        }
        if plugin_params:
            plugin_nodes[plugin_name] = {"ros__parameters": plugin_params}
    ros_parameters["MujocoPlugins.names"] = plugin_names
    return {"/mujoco_server": {"ros__parameters": ros_parameters, **plugin_nodes}}


def _ros1_plugin_config(plugin_config):
    if plugin_config is None:
        return {}
    if isinstance(plugin_config, dict):
        return plugin_config
    return {"MujocoPlugins": plugin_config}


# Applied only when neither a constructor kwarg nor config_files/parameters set the key.
_STARTUP_DEFAULTS = {"headless": True, "unpause": False}

# Sections of a ROS 2 parameter file that the server node reads.
_ROS2_SERVER_SECTIONS = ("/mujoco_server", "mujoco_server", "/**", "**")


def _unconfigured_defaults(config):
    if _is_ros1():
        configured = {key.strip("/") for key in config}
    else:
        configured = set()
        for section in _ROS2_SERVER_SECTIONS:
            node = config.get(section)
            if isinstance(node, dict) and isinstance(node.get("ros__parameters"), dict):
                configured.update(node["ros__parameters"])
    return {key: value for key, value in _STARTUP_DEFAULTS.items() if key not in configured}


def _ros1_nested(flat):
    """Dotted server parameter names are '/'-separated on ROS 1."""
    nested = {}
    for key, value in flat.items():
        *parents, leaf = key.split(".")
        node = nested
        for parent in parents:
            node = node.setdefault(parent, {})
        node[leaf] = value
    return nested


def _description_params(urdf_path, srdf_path, generate_actuators, attach_prefix):
    # The server reads every description key as a string.
    params = {
        "urdf.source": "file",
        "urdf.path": os.fspath(urdf_path),
        "description.generate_actuators": "true" if generate_actuators else "false",
        "description.attach_prefix": str(attach_prefix),
        # load_model_from_description compiles with a fixed base; keep both paths equal.
        "description.base_mode": "fixed",
    }
    if srdf_path:
        params["srdf.source"] = "file"
        params["srdf.path"] = os.fspath(srdf_path)
    return params


def _fetch_topic_content(topic, timeout):
    """Read one std_msgs/String off `topic`, mirroring the C++ ResolveTopicSource
    contract (parameter_interface.cpp): the publisher must be latched
    (transient_local + reliable QoS on ROS 2, latch=True on ROS 1)."""
    if _is_ros1():
        import rospy
        from std_msgs.msg import String

        if not rospy.core.is_initialized():
            rospy.init_node(
                "mujoco_ros_python_description_reader", anonymous=True, disable_signals=True
            )
        try:
            return rospy.wait_for_message(topic, String, timeout=timeout).data
        except rospy.ROSException as exc:
            raise RuntimeError(
                f"Timed out after {timeout:.1f}s waiting for a message on topic "
                f"'{topic}'. The publisher must publish std_msgs/String with "
                "latch=True (a latched publisher)."
            ) from exc

    import rclpy
    from rclpy.qos import DurabilityPolicy
    from rclpy.qos import HistoryPolicy
    from rclpy.qos import QoSProfile
    from rclpy.qos import ReliabilityPolicy
    from std_msgs.msg import String

    if not rclpy.ok():
        rclpy.init()
    node = rclpy.create_node("mujoco_ros_python_description_reader")
    result = {}
    qos = QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
    )
    sub = node.create_subscription(
        String, topic, lambda msg: result.setdefault("data", msg.data), qos
    )
    try:
        deadline = time.monotonic() + timeout
        while "data" not in result:
            if time.monotonic() > deadline:
                raise RuntimeError(
                    f"Timed out after {timeout:.1f}s waiting for a message on topic "
                    f"'{topic}'. The publisher must publish std_msgs/String with "
                    "transient_local + reliable QoS (a latched publisher)."
                )
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        node.destroy_subscription(sub)
        node.destroy_node()
    return result["data"]


def _write_temp_description_file(content, suffix):
    fd, path = tempfile.mkstemp(prefix="mujoco_ros_python_description_", suffix=suffix)
    with os.fdopen(fd, "w", encoding="utf-8") as stream:
        stream.write(content)
    return path


def _studio_owned(feature, instead):
    return NotImplementedError(
        f"{feature} is not available: MuJoCo Studio owns the model and data of a MujocoEnv. {instead}"
    )


_NEW_ENV = (
    "Shut this MujocoEnv down and construct a new one with model_path= or from_description()."
)


class RuntimeSettings:
    """Live view on the settings a MujocoEnv can change."""

    def __init__(self, env):
        object.__setattr__(self, "_env", env)

    def __setattr__(self, name, value):
        if name in ("running", "rt_factor", "gravity"):
            object.__setattr__(self, name, value)
            return
        raise AttributeError(f"'{name}' is not a writable runtime setting")

    @property
    def running(self):
        return self._env.is_running

    @running.setter
    def running(self, value):
        self._env.toggle_paused(not bool(value))

    @property
    def rt_factor(self):
        return self._env.binding.rt_factor

    @rt_factor.setter
    def rt_factor(self, value):
        self._env.set_rt_factor(float(value))

    @property
    def gravity(self):
        return self._env.get_gravity()

    @gravity.setter
    def gravity(self, value):
        self._env.set_gravity(value)

    @property
    def eval_mode(self):
        return self._env.binding.eval_mode


_ENABLE_FLAG_FIELDS = {
    int(mujoco.mjtEnableBit.mjENBL_OVERRIDE): 'override_contacts',
    int(mujoco.mjtEnableBit.mjENBL_ENERGY): 'energy',
    int(mujoco.mjtEnableBit.mjENBL_FWDINV): 'fwd_inv',
    int(mujoco.mjtEnableBit.mjENBL_INVDISCRETE): 'inv_discrete',
}

_DISABLE_FLAG_FIELDS = {
    int(mujoco.mjtDisableBit.mjDSBL_CONSTRAINT): 'constraint_disabled',
    int(mujoco.mjtDisableBit.mjDSBL_EQUALITY): 'equality_disabled',
    int(mujoco.mjtDisableBit.mjDSBL_FRICTIONLOSS): 'frictionloss_disabled',
    int(mujoco.mjtDisableBit.mjDSBL_LIMIT): 'limit_disabled',
    int(mujoco.mjtDisableBit.mjDSBL_CONTACT): 'contact_disabled',
    # Passive is exposed as one option that covers both bits, so either bit maps to it.
    int(mujoco.mjtDisableBit.mjDSBL_SPRING): 'passive_disabled',
    int(mujoco.mjtDisableBit.mjDSBL_DAMPER): 'passive_disabled',
    int(mujoco.mjtDisableBit.mjDSBL_GRAVITY): 'gravity_disabled',
    int(mujoco.mjtDisableBit.mjDSBL_CLAMPCTRL): 'clampctrl_disabled',
    int(mujoco.mjtDisableBit.mjDSBL_WARMSTART): 'warmstart_disabled',
    int(mujoco.mjtDisableBit.mjDSBL_FILTERPARENT): 'filterparent_disabled',
    int(mujoco.mjtDisableBit.mjDSBL_ACTUATION): 'actuation_disabled',
    int(mujoco.mjtDisableBit.mjDSBL_REFSAFE): 'refsafe_disabled',
    int(mujoco.mjtDisableBit.mjDSBL_SENSOR): 'sensor_disabled',
    int(mujoco.mjtDisableBit.mjDSBL_MIDPHASE): 'midphase_disabled',
    int(mujoco.mjtDisableBit.mjDSBL_EULERDAMP): 'eulerdamp_disabled',
    int(mujoco.mjtDisableBit.mjDSBL_ISLAND): 'island',
    int(mujoco.mjtDisableBit.mjDSBL_MULTICCD): 'multiccd',
}

# Runtime option fields that hold the opposite sense of their MuJoCo disable bit.
_INVERTED_DISABLE_FIELDS = frozenset({'island', 'multiccd'})


class MujocoEnv:
    """A Studio-hosted Simulation Server in this process, started paused on its initial model.

    Only one MujocoEnv may run per process at a time. The constructor returns once the model is operational and
    raises when Studio cannot start it. ``headless=False`` shows Studio's window, which then is the viewer.
    ``headless`` and ``unpause`` override ``config_files``/``parameters`` only when passed; unset everywhere, the
    env starts headless and paused.
    """

    _running = False

    def __init__(
        self,
        admin_hash=None,
        initialize_ros=True,
        manage_ros_core=False,
        ros_core_timeout=10.0,
        use_sim_time=True,
        config_files=None,
        parameters=None,
        plugin_config=None,
        model_path=None,
        verbose=False,
        log_levels=None,
        runtime_options=None,
        headless=None,
        unpause=None,
        startup_timeout=30.0,
        _description=None,
        _model_source=None,
    ):
        self._env = None
        # Before any ROS parameter is set: they are process-global, and a refused env's cleanup would delete the
        # running env's.
        if MujocoEnv._running:
            raise RuntimeError(
                "only one MujocoEnv may run per process at a time; shut the other one down first"
            )
        self._temp_param_file = None
        self._ros1_param_keys = []
        self._ros_core = RosCore(
            managed=manage_ros_core, timeout=ros_core_timeout, use_sim_time=use_sim_time
        )
        self._ros_core.start()
        try:
            source_params = {
                key: bool(value)
                for key, value in (("headless", headless), ("unpause", unpause))
                if value is not None
            }
            if model_path is not None:
                model_path = os.fspath(model_path)
                if not Path(model_path).is_file():
                    raise FileNotFoundError(f"model_path '{model_path}' is not a file")
                source_params["modelfile"] = model_path
            source_params.update(_description or {})
            self._prepare_parameters(
                config_files or [], parameters or {}, plugin_config, source_params
            )

            resolved_log_levels = _resolve_log_levels(verbose, log_levels)
            if not _is_ros1():
                _apply_ros2_log_levels(resolved_log_levels)
            if initialize_ros:
                ensure_ros_initialized(_SERVER_NODE)
            if _is_ros1():
                _apply_ros1_log_levels(resolved_log_levels)

            self._env = _StudioHost(
                admin_hash=admin_hash or "",
                params_file=self._temp_param_file or "",
                runtime_options=runtime_options,
                model_path=_model_source or model_path or "",
                startup_timeout=float(startup_timeout),
            )
            MujocoEnv._running = True
        except BaseException:
            self._release_ros_resources()
            raise
        self._settings = RuntimeSettings(self)

    @classmethod
    def from_description(
        cls,
        urdf_path,
        srdf_path="",
        generate_actuators=False,
        attach_prefix="",
        ros_params=None,
        **launch_kw_args,
    ):
        """Studio compiles the initial model from URDF (and SRDF) files."""
        return cls(
            parameters=ros_params,
            _description=_description_params(
                urdf_path, srdf_path, generate_actuators, attach_prefix
            ),
            _model_source=os.fspath(urdf_path),
            **launch_kw_args,
        )

    @classmethod
    def from_description_topic(
        cls,
        urdf_topic='/robot_description',
        srdf_topic="",
        srdf_path="",
        timeout=5.0,
        generate_actuators=False,
        attach_prefix="",
        ros_params=None,
        **launch_kw_args,
    ):
        """Same as from_description, but reads URDF content off a ROS topic
        instead of a file path. srdf_path (a plain filesystem path, e.g. for
        deployments where SRDF stays local-only) takes precedence over
        srdf_topic when both are given. The publisher(s) must be latched
        (see _fetch_topic_content); this mirrors the server-side kTopic
        DescriptionSource convention (description_bundle.hpp). ros_params is
        forwarded to MujocoEnv's own `parameters` kwarg, becoming top-level
        mujoco_server ROS params."""
        temp_files = [
            _write_temp_description_file(_fetch_topic_content(urdf_topic, timeout), ".urdf")
        ]
        try:
            resolved_srdf_path = srdf_path
            if not resolved_srdf_path and srdf_topic:
                temp_files.append(
                    _write_temp_description_file(
                        _fetch_topic_content(srdf_topic, timeout), ".srdf"
                    )
                )
                resolved_srdf_path = temp_files[-1]
            # The server has compiled the model once the constructor returns.
            return cls(
                parameters=ros_params,
                _description=_description_params(
                    temp_files[0], resolved_srdf_path, generate_actuators, attach_prefix
                ),
                _model_source=urdf_topic,
                **launch_kw_args,
            )
        finally:
            for path in temp_files:
                os.unlink(path)

    def _prepare_parameters(self, config_files, parameters, plugin_config, source_params):
        if _is_ros1():
            config = {}
            for config_file in config_files:
                config = _deep_merge(config, _load_yaml_file(os.fspath(config_file)))
            config = _deep_merge(config, parameters)
            config = _deep_merge(config, _ros1_plugin_config(plugin_config))
            config = _deep_merge(config, _unconfigured_defaults(config))
            config = _deep_merge(config, _ros1_nested(source_params))
            import rosgraph

            master = rosgraph.Master("/mujoco_ros_python")
            for key, value in config.items():
                normalized_key = key.strip("/")
                for name in ("/" + normalized_key, f"/{_SERVER_NODE}/" + normalized_key):
                    master.setParam(name, value)
                    self._ros1_param_keys.append(name)
            return

        config = {}
        for config_file in config_files:
            config = _deep_merge(config, _load_yaml_file(os.fspath(config_file)))
        config = _deep_merge(config, {"/mujoco_server": {"ros__parameters": parameters}})
        config = _deep_merge(config, _ros2_plugin_config(plugin_config))
        server_params = {**_unconfigured_defaults(config), **source_params}
        config = _deep_merge(config, {"/mujoco_server": {"ros__parameters": server_params}})

        import yaml

        fd, path = tempfile.mkstemp(prefix="mujoco_ros_python_", suffix=".yaml")
        with os.fdopen(fd, "w", encoding="utf-8") as stream:
            yaml.safe_dump(config, stream)
        self._temp_param_file = path

    def _release_ros_resources(self):
        leaked = []
        if self._ros1_param_keys:
            # A later MujocoEnv must not inherit this one's model source or plugins.
            import rosgraph

            master = rosgraph.Master("/mujoco_ros_python")
            for name in self._ros1_param_keys:
                try:
                    master.deleteParam(name)
                except Exception as exc:
                    leaked.append(f"{name} ({exc})")
            self._ros1_param_keys = []
        if self._ros_core is not None:
            self._ros_core.shutdown()
            self._ros_core = None
        if self._temp_param_file is not None:
            try:
                os.unlink(self._temp_param_file)
            except OSError:
                pass
            self._temp_param_file = None
        if leaked:
            raise RuntimeError(
                "could not delete this MujocoEnv's ROS parameters; a later env would inherit them: "
                + ", ".join(leaked)
            )

    def shutdown(self):
        """Quits Studio and releases the ROS resources. Raises when Studio does not quit in time."""
        native_error = None
        if getattr(self, "_env", None) is not None:
            try:
                self._env.shutdown()
            except BaseException as exc:
                native_error = exc
            finally:
                self._env = None
                MujocoEnv._running = False
        if hasattr(self, "_ros_core"):
            try:
                self._release_ros_resources()
            except RuntimeError as exc:
                if native_error is None:
                    raise
                raise native_error from exc
        if native_error is not None:
            raise native_error

    def step(self, num_steps=1, blocking=True):
        """Advances a paused env by `num_steps`; with `blocking` it returns once they ran.

        A blocking step cannot run while physics is held: inside `with env.lock():`, or while another thread
        holds it, it raises RuntimeError at once instead of waiting."""
        return self._env.step(num_steps, blocking)

    def pause(self, admin_hash=""):
        return self.toggle_paused(True, admin_hash)

    def unpause(self, admin_hash=""):
        return self.toggle_paused(False, admin_hash)

    def toggle_paused(self, paused, admin_hash=""):
        return self._env.toggle_paused(paused, admin_hash)

    def set_rt_factor(self, rt_factor, admin_hash=""):
        """Run at `rt_factor` times real time; values above 1.0 run faster than real time and 0.0 is unbound
        (as fast as possible). A negative, non-finite or below-minimum (0.001) factor raises ValueError.
        """
        return self._env.set_rt_factor(rt_factor, admin_hash)

    def get_gravity(self):
        return self._env.get_gravity()

    def set_gravity(self, gravity, admin_hash=""):
        return self._env.set_gravity(list(gravity), admin_hash)

    def attach_from_string(self, mjcf, parent_name, admin_hash=""):
        """Attaches an MJCF string under a body or frame (or "world") and returns the attached root body name.

        Compile/stage refusals raise RuntimeError and leave the running model unchanged. A plugin Load failure
        after the model swap also raises, but the installed model stays (every Attach restarts all plugins).
        """
        return self._env.attach_from_string(mjcf, parent_name, admin_hash)

    def attach_from_path(self, path, parent_name, admin_hash=""):
        """Like attach_from_string, loading the MJCF from a file; its assets resolve next to the file."""
        return self._env.attach_from_path(os.fspath(path), parent_name, admin_hash)

    def attach_from_spec(self, spec, parent_name, admin_hash=""):
        """Like attach_from_string, for a mujoco.MjSpec. Studio attaches a copy; the caller keeps the spec."""
        return self._env.attach_from_spec(spec, parent_name, admin_hash)

    def detach_body(self, body_name, admin_hash=""):
        """Removes a body and its subtree. Raises RuntimeError when the body is unknown (prior model kept) or when
        a plugin Load fails after the detach swap (installed model stays; all plugins restart)."""
        self._env.detach_body(body_name, admin_hash)

    def reset(self, admin_hash=""):
        """Resets the simulation to the selected keyframe, or the model defaults, as Studio's Reset does.

        Blocks until Studio ran it. Raises RuntimeError when refused (wrong admin hash, no running host).
        """
        self._env.reset(admin_hash)

    def reload(self, admin_hash=""):
        """Reloads the model file Studio loaded; the running state is discarded and `model` / `data` retarget.

        Blocks until the new model is bound. Raises RuntimeError when refused or when the file no longer loads;
        Studio is then left on an empty model (`model.nq == 0`) until a later reload succeeds. Studio takes the
        speed from the model again. After a timeout error a reload that already started may still complete.
        """
        self._env.reload(admin_hash)

    def reload_world(self, admin_hash=""):
        """Recomposes only the world of a description-bundle model, keeping the robot and the running dynamics.

        A model without a description-bundle session (for example a plain .mjb) gets a stock reload() plus a warning
        in the host log. Raises RuntimeError when refused or failed; the prior model is kept where possible,
        and, for a description-bundle model, while a model edit made in `lock()` is still pending (use `reload()`
        to discard it).
        """
        self._env.reload_world(admin_hash)

    @property
    def runtime_options(self):
        return self._env.runtime_options

    def apply_runtime_options(self, values):
        return self._env.apply_runtime_options(values)

    @property
    def model_valid(self):
        return self._env.model_valid

    @property
    def settings(self):
        return self._settings

    @property
    def sim_info(self):
        return self._env.sim_info

    @property
    def plugin_stats(self):
        return self._env.plugin_stats

    @property
    def plugins(self):
        return [bind_plugin(plugin) for plugin in self._env.plugins]

    @property
    def plugin_names(self):
        return self._env.plugin_names

    @property
    def sensors(self):
        return self._env.sensors

    @property
    def handle_namespace(self):
        return self._env.handle_namespace

    @property
    def is_running(self):
        return self._env.is_running

    def load_from_path(self, path):
        raise _studio_owned("Loading another model", _NEW_ENV)

    def load_from_string(self, model_xml, filename=''):
        raise _studio_owned("Loading another model", _NEW_ENV)

    def load_model_from_string(self, model_or_path):
        raise _studio_owned("Loading another model", _NEW_ENV)

    def lock(self):
        """Context manager that holds Studio's physics thread for the whole ``with`` body.

        Nothing steps and no model is swapped meanwhile, so ``data.time`` stays put and ``model.nq``
        and ``len(data.qpos)`` always come from the same Model Generation. Inside the body, assigning
        a whole attribute of ``env.data`` or ``env.model`` writes it at once, on the physics thread
        (``data.qpos = values``). The value must have the live field's exact shape and finite numbers.
        Only the state and input arrays of ``env.data`` and the documented parameters of ``env.model``
        (masses, inertias, sizes, friction, gains, ...) are writable; ``env.model.opt`` is not (use
        ``apply_runtime_options``), and neither are derived arrays, indices, types or sizes.
        Arrays you read stay read-only copies, so ``data.qpos[0] = x`` raises ValueError even here.
        ``env.step()`` inside the block raises RuntimeError, and leaving the block from another thread
        raises RuntimeError and keeps the hold. A model edit stays pending until the next recompile,
        so ``reload_world()`` of a description-bundle model refuses until then; ``reload()`` discards it.
        A held lock also freezes Studio's own window and every other Control API call, which fail
        with RuntimeError ("Timed out") after 2 s: keep the body short. Nested ``lock()`` blocks of one
        thread share the outermost hold; a second thread's ``lock()`` raises RuntimeError.
        ``shutdown()`` ends a hold that is still open."""
        return self._env.lock()

    def batch_edit(self):
        """Context manager that stages ``env.data`` writes and applies them together on a clean exit.

        Inside the ``with`` body, assigning a whole attribute of ``env.data`` (``data.qpos = values``)
        is only recorded: ``env.data`` still shows the live values until the body ends. Each write is
        checked when staged (writable field, exact shape, finite numbers, integers in range). A clean exit applies every
        staged write in one call on the physics thread; they are all checked against the live model
        first, so a failing apply (for example a recompile that changed a size) changes nothing and
        raises. An exception in the body drops everything staged. If the apply itself fails (physics
        wait timeout, host shut down) the batch is consumed and its edits are lost. Physics is not held: the simulation
        may step between staging and the apply. Item or slice assignment still raises, as in
        ``lock()``. Only ``env.data`` can be staged (use ``lock()`` for model edits); ``batch_edit()``
        does not nest and cannot be combined with ``lock()``: both raise RuntimeError."""
        return self._env.batch_edit()

    @property
    def model(self):
        """Live view of Studio's mjModel, resolved against the current Model Generation on every
        attribute access, so it stays usable across recompiles and attaches.

        Each read takes the physics hold and returns a detached copy (arrays are read-only). Stores
        raise RuntimeError outside ``with env.lock():``, where they apply immediately; only the
        documented parameters (masses, inertias, sizes, friction, gains, ...) are writable, and they
        reach the next recompile. ``opt`` and ``stat`` are read-only: use ``apply_runtime_options``.
        The view is not a ``mujoco.MjModel`` and cannot be passed to ``mujoco.mj_*``. Not exposed yet: names and named accessors, ``vis``, and the
        contact, solver, warning and timer statistics (``contact`` raises NotImplementedError). Reads
        of different attributes outside ``lock()`` are separate snapshots: a recompile between ``nq``
        and ``qpos`` can yield sizes from two generations (``env.binding.model_generation`` tells
        them apart); inside ``lock()`` they agree."""
        return self._env.model

    @property
    def data(self):
        """Live view of Studio's mjData, resolved against the current Model Generation on every
        attribute access, so it stays usable across recompiles and attaches.

        Each read takes the physics hold and returns a detached copy (arrays are read-only). Stores
        raise RuntimeError outside ``with env.lock():``, where they apply immediately; only ``time``,
        the state (``qpos``, ``qvel``, ``act``), the inputs (``ctrl``, ``qfrc_applied``, ``xfrc_applied``,
        ``mocap_*``, ``eq_active``, ``userdata``) and ``qacc_warmstart`` are writable. The view is not a
        ``mujoco.MjData`` and cannot be passed to ``mujoco.mj_*``. Not exposed yet: names and named
        accessors, ``vis``, and the contact, solver, warning and timer statistics (``contact`` raises
        NotImplementedError). Reads of different attributes outside ``lock()`` are separate
        snapshots: a recompile between ``nq`` and ``qpos`` can yield sizes from two generations
        (``env.binding.model_generation`` tells them apart); inside ``lock()`` they agree."""
        return self._env.data

    def attach_viewer(self, active=True):
        raise _studio_owned(
            "attach_viewer()", "Construct the MujocoEnv with headless=False to see Studio."
        )

    def set_enableflag(self, bit: int, enable: bool):
        if isinstance(bit, mujoco._enums.mjtEnableBit):
            bit = bit.value
        field = _ENABLE_FLAG_FIELDS.get(int(bit))
        if field is None:
            raise ValueError(f'unsupported enable flag bit: {bit}')
        current = getattr(self.runtime_options, field)
        if current == enable:
            return
        self.apply_runtime_options({field: enable})

    def set_disableflag(self, bit: int, disable: bool):
        if isinstance(bit, mujoco._enums.mjtDisableBit):
            bit = bit.value
        field = _DISABLE_FLAG_FIELDS.get(int(bit))
        if field is None:
            raise ValueError(f'unsupported disable flag bit: {bit}')
        value = not disable if field in _INVERTED_DISABLE_FIELDS else disable
        current = getattr(self.runtime_options, field)
        if current == value:
            return
        self.apply_runtime_options({field: value})

    def toggle_enableflag(self, bit: int):
        if isinstance(bit, mujoco._enums.mjtEnableBit):
            bit = bit.value
        field = _ENABLE_FLAG_FIELDS.get(int(bit))
        if field is None:
            raise ValueError(f'unsupported enable flag bit: {bit}')
        current = getattr(self.runtime_options, field)
        self.apply_runtime_options({field: not current})

    def toggle_disableflag(self, bit: int):
        if isinstance(bit, mujoco._enums.mjtDisableBit):
            bit = bit.value
        field = _DISABLE_FLAG_FIELDS.get(int(bit))
        if field is None:
            raise ValueError(f'unsupported disable flag bit: {bit}')
        current = getattr(self.runtime_options, field)
        self.apply_runtime_options({field: not current})

    @property
    def binding(self):
        return self._env

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_value, traceback):
        self.shutdown()

    def __del__(self):
        self.shutdown()
