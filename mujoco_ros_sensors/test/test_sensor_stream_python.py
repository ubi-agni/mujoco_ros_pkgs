#!/usr/bin/env python3
"""Python streams-only sensor API: plugin.sensors[name].config / .data / .gt_data."""

from pathlib import Path
import subprocess
import sys
import time
import unittest

from ament_index_python.packages import get_package_share_directory

import mujoco_ros_sensors  # noqa: F401  (registers the plugin binding)
from mujoco_nexus.ros import MujocoEnv
from mujoco_nexus.ros.plugins import bind_plugin

PLUGIN = {"name": "mujoco_ros_sensors", "type": "mujoco_nexus_ros_sensors/MujocoRosSensorsPlugin"}
MODEL = Path(get_package_share_directory("mujoco_ros_sensors")) / "test" / "sensors_world.xml"
COMPOUND_MODEL = (
    Path(get_package_share_directory("mujoco_ros_sensors")) / "test" / "sensors_compound_world.xml"
)
CMP = "MujocoPlugins.mujoco_ros_sensors.compound_sensors"
CONFIG_DIR = Path(get_package_share_directory("mujoco_ros_sensors")) / "config"


def load_example_configs():
    """Example YAMLs are the single source: ROS 1 list-of-maps -> {name: (type, roles, rate)}, ROS 2 -> params."""
    import yaml

    ros1 = yaml.safe_load((CONFIG_DIR / "example_compound_sensors.yaml").read_text())
    compounds = {}
    for entry in ros1["MujocoPlugins"][0]["compound_sensors"]:
        roles = {k: v for k, v in entry.items() if k not in ("name", "type", "update_rate")}
        compounds[entry["name"]] = (entry["type"], roles, entry.get("update_rate", 0.0))
    ros2 = yaml.safe_load((CONFIG_DIR / "example_compound_sensors.ros2.yaml").read_text())
    params = {
        k: v for k, v in ros2["/mujoco_server"]["ros__parameters"].items() if k.startswith(CMP)
    }
    return compounds, params


COMPOUNDS, EXAMPLE_PARAMS = load_example_configs()


# Sideways gravity swings the hanging arm, so velocity sensors read nonzero values.
SIDEWAYS_GRAVITY = [9.81, 0.0, 0.0]


# Same as C++ kRelTol in mujoco_compound_sensors_test.cpp (EXPECT_SAMPLE).
SAMPLE_REL_TOL = 2e-2


def register_noise(env, sensor, sigma):
    import rclpy
    from mujoco_ros_msgs.msg import SensorNoiseModel
    from mujoco_ros_msgs.srv import RegisterSensorNoiseModels

    if not rclpy.ok():
        rclpy.init()
    node = rclpy.create_node("sensor_noise_client")
    try:
        client = node.create_client(
            RegisterSensorNoiseModels,
            "/mujoco_server/mujoco_ros_sensors/sensors/register_noise_models",
        )
        assert client.wait_for_service(timeout_sec=5.0), "register_noise_models service missing"
        model = SensorNoiseModel()
        model.sensor_name = sensor
        model.set_flag = 1
        model.mean = [0.0, 0.0, 0.0]
        model.std = [sigma, 0.0, 0.0]
        req = RegisterSensorNoiseModels.Request()
        req.noise_models = [model]
        future = client.call_async(req)
        rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
        assert future.result() is not None and future.result().success
    finally:
        node.destroy_node()


class SensorStreamPythonTest(unittest.TestCase):
    def compound_params(self, **rates):
        params = dict(EXAMPLE_PARAMS)
        for name, rate in rates.items():
            params[f"{CMP}.{name}.update_rate"] = rate
        return params

    def open_env(self, eval_mode=False, parameters=None, model=MODEL):
        params = dict(parameters or {})
        if eval_mode:
            params["eval_mode"] = True
        # Starts paused: only explicit step() advances physics, so reads are deterministic.
        env = MujocoEnv(
            model_path=model,
            plugin_config=[PLUGIN],
            admin_hash="some_hash" if eval_mode else None,
            parameters=params,
        )
        self.addCleanup(env.shutdown)
        plugin = bind_plugin(env.plugins[0])
        return env, plugin

    def test_stream_data_without_subscriber(self):
        env, plugin = self.open_env()
        self.assertTrue(env.set_gravity(SIDEWAYS_GRAVITY))
        env.step(50)
        s = plugin.sensors["vel_EE"]
        self.assertTrue(s.config.frame_id)
        msg = s.data
        truth = s.gt_data
        # Truth-aligned: no noise registered, so data equals the ground truth.
        self.assertEqual(msg.vector, truth.vector)
        self.assertEqual(msg.header.frame_id, s.config.frame_id)
        self.assertTrue(
            abs(msg.vector.x) > 1e-3 or abs(msg.vector.z) > 1e-3, "sensor must actually move"
        )

    def test_reads_are_pinned_to_the_step(self):
        # Studio re-forwards the paused model every frame; reads must still show the step's LastStage sample.
        env, plugin = self.open_env()
        self.assertTrue(env.set_gravity(SIDEWAYS_GRAVITY))
        s = plugin.sensors["vel_joint2"]
        env.step(1)
        time.sleep(0.2)
        # The first step starts at rest, and mj_step evaluates sensors before integrating.
        self.assertEqual(0.0, s.data.value)
        self.assertEqual(0.0, s.gt_data.value)
        env.step(1)
        time.sleep(0.2)
        self.assertNotEqual(0.0, s.data.value)
        self.assertEqual(s.gt_data.value, s.data.value)

    def test_gt_data_available_in_train_mode(self):
        env, plugin = self.open_env()
        gt = plugin.sensors["vel_joint2"].gt_data
        self.assertTrue(hasattr(gt, "value"))

    def run_isolated(self, inner_name):
        # Tests with their own plugin params run in a fresh interpreter to stay independent.
        proc = subprocess.run(
            [sys.executable, __file__, "--inner", inner_name],
            capture_output=True,
            text=True,
            timeout=120,
        )
        self.assertEqual(0, proc.returncode, proc.stdout[-3000:] + proc.stderr[-3000:])

    def test_gt_data_unavailable_in_eval_mode(self):
        self.run_isolated("inner_gt_data_unavailable_in_eval_mode")

    def test_data_ignores_update_rate(self):
        self.run_isolated("inner_data_ignores_update_rate")

    def inner_gt_data_unavailable_in_eval_mode(self):
        env, plugin = self.open_env(eval_mode=True)
        self.assertTrue(env.settings.eval_mode)
        with self.assertRaisesRegex(RuntimeError, "eval mode"):
            _ = plugin.sensors["vel_EE"].gt_data
        # Noisy data stays readable in eval mode.
        _ = plugin.sensors["vel_EE"].data

    def inner_data_ignores_update_rate(self):
        # 1 Hz would publish ~once per 1000 steps of 1 ms; Python must still see every step.
        env, plugin = self.open_env(
            parameters={"MujocoPlugins.mujoco_ros_sensors.vel_joint2.update_rate": 1.0}
        )
        s = plugin.sensors["vel_joint2"]
        self.assertEqual(s.config.update_rate, 1.0)
        self.assertTrue(env.set_gravity(SIDEWAYS_GRAVITY))
        seen = []
        for _ in range(5):
            env.step(1)
            seen.append(s.data.value)
            self.assertEqual(seen[-1], s.gt_data.value)
        self.assertEqual(len(set(seen)), len(seen), "every step must yield a new value")

    def test_example_configs_agree(self):
        # ROS 1 list-of-maps and ROS 2 flat keys must describe the same compounds.
        self.assertEqual(
            set(COMPOUNDS), {"ee_wrench", "ee_twist", "ee_accel", "ee_pose", "ee_imu", "ee_odom"}
        )
        self.assertEqual(EXAMPLE_PARAMS[CMP], list(COMPOUNDS))
        rebuilt = {CMP: list(COMPOUNDS)}
        for name, (kind, roles, rate) in COMPOUNDS.items():
            rebuilt[f"{CMP}.{name}.type"] = kind
            for role, sensor in roles.items():
                rebuilt[f"{CMP}.{name}.{role}"] = sensor
            if rate:
                rebuilt[f"{CMP}.{name}.update_rate"] = rate
        self.assertEqual(rebuilt, EXAMPLE_PARAMS)

    def test_compound_types_and_parts_hidden(self):
        self.run_isolated("inner_compound_types_and_parts_hidden")

    def test_compound_data_ignores_update_rate(self):
        self.run_isolated("inner_compound_data_ignores_update_rate")

    def inner_compound_types_and_parts_hidden(self):
        env, plugin = self.open_env(parameters=self.compound_params(), model=COMPOUND_MODEL)
        env.step(5)
        expected = {
            "ee_wrench": "WrenchStamped",
            "ee_twist": "TwistStamped",
            "ee_accel": "AccelStamped",
            "ee_pose": "PoseStamped",
            "ee_imu": "Imu",
            "ee_odom": "Odometry",
        }
        for name, type_name in expected.items():
            s = plugin.sensors[name]
            self.assertEqual(type(s.data).__name__, type_name, name)
            self.assertEqual(type(s.gt_data).__name__, type_name, name)
            self.assertEqual(s.config.update_rate, COMPOUNDS[name][2], name)
            for sensor in COMPOUNDS[name][1].values():
                self.assertNotIn(sensor, plugin.sensors, f"{sensor} claimed by {name}")
        w = plugin.sensors["ee_wrench"]
        self.assertEqual(w.config.frame_id, "link_a")
        self.assertEqual(w.data.header.frame_id, "link_a")
        expected = w.gt_data.wrench.force.x
        self.assertAlmostEqual(
            w.data.wrench.force.x,
            expected,
            delta=SAMPLE_REL_TOL * max(1.0, abs(expected)),
        )
        self.assertEqual(plugin.sensors["ee_odom"].data.child_frame_id, "world")

    def inner_compound_data_ignores_update_rate(self):
        # 1 Hz throttles the ROS publish only; Python must still see every step.
        env, plugin = self.open_env(
            parameters=self.compound_params(ee_wrench=1.0), model=COMPOUND_MODEL
        )
        s = plugin.sensors["ee_wrench"]
        self.assertEqual(s.config.update_rate, 1.0)
        seen = []
        for _ in range(5):
            env.step(1)
            seen.append(s.data.wrench.force.x)
            expected = s.gt_data.wrench.force.x
            self.assertAlmostEqual(
                seen[-1],
                expected,
                delta=SAMPLE_REL_TOL * max(1.0, abs(expected)),
            )
        self.assertGreater(len(set(seen)), 1, "value must change step to step")

    def test_removed_configs_api(self):
        env, plugin = self.open_env()
        self.assertFalse(hasattr(plugin, "configs"))
        self.assertFalse(hasattr(plugin, "configs_dict"))

    def test_dict_like_map(self):
        env, plugin = self.open_env()
        self.assertIn("vel_EE", plugin.sensors)
        self.assertNotIn("nope", plugin.sensors)
        self.assertIn("vel_EE", list(plugin.sensors))
        self.assertEqual(len(plugin.sensors), len(plugin.sensors.keys()))
        with self.assertRaises(KeyError):
            plugin.sensors["nope"]

    def test_two_data_reads_same_step_equal_with_noise(self):
        env, plugin = self.open_env()
        register_noise(env, "vel_joint2", sigma=1.0)
        s = plugin.sensors["vel_joint2"]
        env.step(1)
        first = s.data
        self.assertEqual(first, s.data)
        self.assertEqual(first.value, s.data.value)
        self.assertNotEqual(first.value, s.gt_data.value, "noise must be applied")
        self.assertEqual(s.gt_data, s.gt_data)
        env.step(1)
        self.assertNotEqual(first.value, s.data.value, "new step draws new noise")

    def test_held_stream_fails_loud_after_shutdown(self):
        env, plugin = self.open_env()
        held = plugin.sensors["vel_EE"]
        env.shutdown()
        for attr in ("config", "data", "gt_data"):
            with self.assertRaises((RuntimeError, KeyError)):
                getattr(held, attr)


if __name__ == "__main__":
    result = None
    try:
        if len(sys.argv) == 3 and sys.argv[1] == "--inner":
            result = unittest.TextTestRunner().run(SensorStreamPythonTest(sys.argv[2]))
        else:
            result = unittest.main(argv=[sys.argv[0]], exit=False).result
    finally:
        try:
            import rclpy

            if rclpy.ok():
                rclpy.shutdown()
        except ImportError:
            pass
    sys.exit(0 if result is not None and result.wasSuccessful() else 1)
