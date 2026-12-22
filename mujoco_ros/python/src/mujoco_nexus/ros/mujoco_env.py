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

from mujoco_nexus._env_base import EnvBase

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


class MujocoEnv(EnvBase):
    """A Studio-hosted Simulation Server in this process, started paused on its initial model.

    Only one MujocoEnv may run per process at a time. The constructor returns once the model is operational and
    raises when Studio cannot start it. ``headless=False`` shows Studio's window, which then is the viewer.
    ``headless`` and ``unpause`` override ``config_files``/``parameters`` only when passed; unset everywhere, the
    env starts headless and paused.
    """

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
        self._ensure_none_running()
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

            self._adopt(
                _StudioHost(
                    admin_hash=admin_hash or "",
                    params_file=self._temp_param_file or "",
                    runtime_options=runtime_options,
                    model_path=_model_source or model_path or "",
                    startup_timeout=float(startup_timeout),
                )
            )
        except BaseException:
            self._release_ros_resources()
            raise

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

    def _release_resources(self):
        if hasattr(self, "_ros_core"):
            self._release_ros_resources()

    @property
    def plugins(self):
        return [bind_plugin(plugin) for plugin in self._env.plugins]

    @property
    def sensors(self):
        return self._env.sensors
