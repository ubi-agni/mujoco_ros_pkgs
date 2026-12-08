#!/usr/bin/env python3
"""MujocoEnv on the Studio host: Studio owns model, data and stepping, Python drives the Middleware Core."""

from pathlib import Path
import sys
import tempfile
import threading
import unittest

import pymujoco_ros
import yaml

from mujoco_ros import MujocoEnv
from mujoco_ros import RosCore
from mujoco_ros import viewer


def get_package_share_directory(package_name):
    try:
        from ament_index_python.packages import get_package_share_directory as get_ament_share

        return Path(get_ament_share(package_name))
    except ImportError:
        import rospkg

        return Path(rospkg.RosPack().get_path(package_name))


def is_ros1():
    try:
        import rosgraph  # noqa: F401
    except ImportError:
        return False
    return True


def pendulum_world():
    return get_package_share_directory("mujoco_ros") / "assets" / "pendulum_world.xml"


BALL_MJCF = """<mujoco>
  <worldbody>
    <body name="ball" pos="0 0 2">
      <freejoint/>
      <geom name="ball_geom" type="sphere" size="0.1"/>
    </body>
  </worldbody>
</mujoco>"""


def assert_other_thread_runs_during_blocking_call(blocking_call):
    worker_at_barrier = threading.Event()
    continue_worker = threading.Event()
    progress = threading.Event()

    def worker():
        worker_at_barrier.set()
        continue_worker.wait(timeout=2.0)
        progress.set()

    worker_thread = threading.Thread(target=worker)
    worker_thread.start()
    assert worker_at_barrier.wait(timeout=2.0), 'worker did not reach blocked section'
    blocking_thread = threading.Thread(target=blocking_call)
    blocking_thread.start()
    continue_worker.set()
    blocking_thread.join(timeout=10.0)
    worker_thread.join(timeout=2.0)
    assert not blocking_thread.is_alive(), 'blocking call did not finish'
    assert progress.is_set(), 'expected another Python thread to run during blocking call'


def shutdown_rclpy_if_needed():
    try:
        import rclpy
    except ImportError:
        return
    if rclpy.ok():
        rclpy.shutdown()


class PythonBindingsTest(unittest.TestCase):
    def assertVectorAlmostEqual(self, actual, expected):
        self.assertEqual(len(expected), len(actual))
        for a, e in zip(actual, expected):
            self.assertAlmostEqual(a, e)

    def test_native_module_exposes_version(self):
        self.assertTrue(pymujoco_ros.__mujoco_version__)

    def test_existing_ros_context_is_accepted(self):
        with RosCore(managed=False) as core:
            self.assertFalse(core.owns_core)

    def test_starts_paused_on_the_initial_model(self):
        with MujocoEnv(model_path=pendulum_world()) as env:
            self.assertTrue(env.model_valid)
            self.assertFalse(env.is_running)
            sim_info = env.sim_info
            self.assertTrue(sim_info.model_valid)
            self.assertTrue(sim_info.paused)
            self.assertIn("pendulum_world.xml", sim_info.model_path)
            self.assertEqual("/mujoco_server", env.handle_namespace)
            self.assertEqual([], env.plugins)
            self.assertEqual([], env.plugin_names)
            self.assertEqual([], env.plugin_stats)

    def test_unpause_at_startup(self):
        with MujocoEnv(model_path=pendulum_world(), unpause=True) as env:
            self.assertTrue(env.is_running)

    def test_configured_startup_values_are_not_replaced_by_kwarg_defaults(self):
        with MujocoEnv(model_path=pendulum_world(), parameters={"unpause": True}) as env:
            self.assertTrue(env.is_running)
        node = {"unpause": True}
        config = node if is_ros1() else {"/mujoco_server": {"ros__parameters": node}}
        with tempfile.NamedTemporaryFile("w", suffix=".yaml") as config_file:
            yaml.safe_dump(config, config_file)
            config_file.flush()
            with MujocoEnv(model_path=pendulum_world(), config_files=[config_file.name]) as env:
                self.assertTrue(env.is_running)

    def test_explicit_startup_kwargs_win_over_configuration(self):
        with MujocoEnv(
            model_path=pendulum_world(), parameters={"unpause": True}, unpause=False
        ) as env:
            self.assertFalse(env.is_running)

    def test_python_api_mutations_reach_the_core(self):
        import mujoco

        with MujocoEnv(model_path=pendulum_world()) as env:
            self.assertTrue(env.unpause())
            self.assertTrue(env.is_running)
            self.assertTrue(env.pause())
            self.assertFalse(env.is_running)
            self.assertTrue(env.toggle_paused(False))
            self.assertTrue(env.is_running)
            self.assertTrue(env.toggle_paused(True))

            self.assertTrue(env.set_rt_factor(0.5))
            self.assertAlmostEqual(env.sim_info.rt_setting, 0.5)
            for invalid in (-1.0, float("nan"), 0.0001):
                with self.assertRaises(ValueError):
                    env.set_rt_factor(invalid)
            self.assertAlmostEqual(env.sim_info.rt_setting, 0.5)
            self.assertTrue(env.set_rt_factor(0.3))
            self.assertAlmostEqual(env.sim_info.rt_setting, 0.3)

            self.assertTrue(env.set_gravity([0.0, 0.0, -3.21]))
            self.assertVectorAlmostEqual(env.get_gravity(), [0.0, 0.0, -3.21])
            with self.assertRaises(ValueError):
                env.set_gravity([0.0, -1.0])

            env.set_enableflag(mujoco.mjtEnableBit.mjENBL_ENERGY, True)
            self.assertTrue(env.runtime_options.energy)
            unchanged = env.runtime_options
            env.set_enableflag(mujoco.mjtEnableBit.mjENBL_ENERGY, True)
            self.assertEqual(env.runtime_options, unchanged)
            env.toggle_enableflag(mujoco.mjtEnableBit.mjENBL_ENERGY)
            self.assertFalse(env.runtime_options.energy)

            env.set_disableflag(mujoco.mjtDisableBit.mjDSBL_SENSOR, True)
            self.assertTrue(env.runtime_options.sensor_disabled)
            env.toggle_disableflag(mujoco.mjtDisableBit.mjDSBL_SENSOR)
            self.assertFalse(env.runtime_options.sensor_disabled)
            # Islanding is on by default; the disable bit inverts the `island` option.
            self.assertTrue(env.runtime_options.island)
            env.set_disableflag(mujoco.mjtDisableBit.mjDSBL_ISLAND, True)
            self.assertFalse(env.runtime_options.island)
            # Passive covers spring and damper together.
            env.set_disableflag(mujoco.mjtDisableBit.mjDSBL_SPRING, True)
            self.assertTrue(env.runtime_options.passive_disabled)
            env.set_disableflag(mujoco.mjtDisableBit.mjDSBL_DAMPER, False)
            self.assertFalse(env.runtime_options.passive_disabled)

            self.assertTrue(env.step(100))
            self.assertEqual(0, env.sim_info.pending_sim_steps)
            self.assertFalse(env.is_running)

    def test_SetRtFactorAboveOneRunsFasterThanRealtimePreset(self):
        with MujocoEnv(model_path=pendulum_world()) as env:
            self.assertTrue(env.set_rt_factor(2.0))
            self.assertAlmostEqual(env.sim_info.rt_setting, 2.0, places=4)
            self.assertAlmostEqual(env.settings.rt_factor, 2.0, places=4)
            # A preset after a non-preset factor must still take effect.
            self.assertTrue(env.set_rt_factor(1.0))
            self.assertAlmostEqual(env.sim_info.rt_setting, 1.0, places=4)

    def test_SetRtFactorZeroSelectsUnbound(self):
        with MujocoEnv(model_path=pendulum_world()) as env:
            self.assertTrue(env.set_rt_factor(0.0))
            self.assertEqual(env.sim_info.rt_setting, 0.0)
            self.assertTrue(env.set_rt_factor(0.5))
            self.assertAlmostEqual(env.sim_info.rt_setting, 0.5)

    def test_DefaultRtFactorStaysBounded(self):
        with MujocoEnv(model_path=pendulum_world()) as env:
            self.assertGreater(env.sim_info.rt_setting, 0.0)
            self.assertLessEqual(env.sim_info.rt_setting, 1.0)

    def test_runtime_settings_proxy_writes_through(self):
        with MujocoEnv(model_path=pendulum_world()) as env:
            env.settings.running = True
            self.assertTrue(env.is_running)
            env.settings.running = False
            self.assertFalse(env.is_running)

            env.settings.rt_factor = 0.25
            self.assertAlmostEqual(env.settings.rt_factor, 0.25)

            env.settings.gravity = [0.0, 0.0, -4.56]
            self.assertVectorAlmostEqual(env.settings.gravity, [0.0, 0.0, -4.56])
            self.assertFalse(env.settings.eval_mode)

            for removed in ("busywait", "render_backpressure_policy", "headless"):
                with self.assertRaises(AttributeError):
                    setattr(env.settings, removed, 1)

    def test_runtime_options_startup_patch_apply_and_rollback(self):
        with MujocoEnv(
            model_path=pendulum_world(), runtime_options={"timestep": 0.002, "iterations": 50}
        ) as env:
            before = env.runtime_options
            self.assertAlmostEqual(before.timestep, 0.002)
            self.assertEqual(before.iterations, 50)

            applied = env.apply_runtime_options({"timestep": 0.003})
            self.assertAlmostEqual(applied.timestep, 0.003)

            with self.assertRaisesRegex(ValueError, "solimp"):
                env.apply_runtime_options({"timestep": 0.004, "solimp": "0.9 0.95"})
            self.assertEqual(env.runtime_options, applied)

    def test_runtime_options_reject_invalid_startup_values(self):
        with self.assertRaisesRegex(ValueError, "solimp"):
            MujocoEnv(model_path=pendulum_world(), runtime_options={"solimp": "0.9 0.95"})

    def test_model_path_accepts_pathlike_and_rejects_missing_files(self):
        with MujocoEnv(model_path=pendulum_world()) as env:
            self.assertTrue(env.model_valid)
        with self.assertRaises(FileNotFoundError):
            MujocoEnv(model_path="/does/not/exist.xml")

    def test_unsupported_server_parameters_fail_the_start(self):
        with self.assertRaisesRegex(RuntimeError, "num_steps is not supported"):
            MujocoEnv(model_path=pendulum_world(), parameters={"num_steps": 5})
        # The failed start left no Studio host behind.
        with MujocoEnv(model_path=pendulum_world()) as env:
            self.assertTrue(env.model_valid)

    def test_sequential_environments_and_one_at_a_time(self):
        for _ in range(3):
            env = MujocoEnv(model_path=pendulum_world())
            self.assertTrue(env.model_valid)
            with self.assertRaisesRegex(RuntimeError, "only one MujocoEnv"):
                MujocoEnv(model_path=pendulum_world())
            env.shutdown()
            env.shutdown()

    def test_calls_after_shutdown_fail_loudly(self):
        env = MujocoEnv(model_path=pendulum_world())
        binding = env.binding
        sensors = env.sensors
        env.shutdown()
        with self.assertRaisesRegex(RuntimeError, "not running"):
            binding.step(1)
        with self.assertRaisesRegex(RuntimeError, "not running"):
            binding.toggle_paused(False)
        with self.assertRaisesRegex(RuntimeError, "not running"):
            sensors.names()

    def test_owner_only_surfaces_fail_loudly(self):
        with MujocoEnv(model_path=pendulum_world()) as env:
            for call in (
                lambda: env.load_from_path(pendulum_world()),
                lambda: env.load_from_string("<mujoco/>"),
                lambda: env.load_model_from_string(str(pendulum_world())),
                env.reset,
                lambda: env.model,
                lambda: env.data,
                env.attach_viewer,
                lambda: viewer.launch(env),
                lambda: viewer.launch_passive(env),
            ):
                with self.assertRaisesRegex(NotImplementedError, "Studio"):
                    call()
            for removed in (
                "wait_for_operational_status_idle",
                "operational_status",
                "render_backpressure_policy",
                "start_physics_loop",
                "load_count",
                "sim_state",
                "filename",
            ):
                self.assertFalse(hasattr(env, removed), removed)
            self.assertTrue(env.model_valid)

    def test_sensors_hub_is_valid_and_empty_without_sensor_plugin(self):
        with MujocoEnv(model_path=pendulum_world()) as env:
            self.assertTrue(env.sensors.empty())
            self.assertEqual([], env.sensors.names())
            self.assertEqual([], env.sensors.native.names())
            self.assertEqual([], env.sensors.custom.names())
            self.assertNotIn("missing", env.sensors)
            with self.assertRaises(KeyError):
                env.sensors["missing"]
            with self.assertRaises(KeyError):
                env.sensors.native["missing"]

    def test_eval_mode_requires_the_admin_hash(self):
        with MujocoEnv(
            model_path=pendulum_world(), admin_hash="secret", parameters={"eval_mode": True}
        ) as env:
            self.assertTrue(env.settings.eval_mode)
            # Only pausing a running evaluation needs the hash.
            self.assertTrue(env.unpause("wrong"))
            self.assertFalse(env.pause("wrong"))
            self.assertTrue(env.is_running)
            self.assertFalse(env.set_rt_factor(0.5, "wrong"))
            self.assertFalse(env.set_gravity([0.0, 0.0, -1.0], "wrong"))
            self.assertTrue(env.pause("secret"))
            self.assertFalse(env.is_running)
            self.assertTrue(env.set_rt_factor(0.5, "secret"))
            self.assertTrue(env.set_gravity([0.0, 0.0, -1.0], "secret"))

    def test_step_releases_gil_for_other_python_threads(self):
        with MujocoEnv(model_path=pendulum_world()) as env:
            assert_other_thread_runs_during_blocking_call(lambda: env.step(200))

    def test_attach_from_string_and_detach_round_trip(self):
        with MujocoEnv(model_path=pendulum_world()) as env:
            self.assertEqual("ball", env.attach_from_string(BALL_MJCF, "world"))
            # The name is live in the model now: a second attach of the same body is refused.
            with self.assertRaises(RuntimeError):
                env.attach_from_string(BALL_MJCF, "world")
            env.detach_body("ball")
            with self.assertRaises(RuntimeError):
                env.detach_body("ball")
            self.assertEqual("ball", env.attach_from_string(BALL_MJCF, "world"))
            self.assertTrue(env.model_valid)
            self.assertTrue(env.step(5))

    def test_attach_failures_raise_and_keep_the_model(self):
        with MujocoEnv(model_path=pendulum_world()) as env:
            with self.assertRaises(RuntimeError):
                env.attach_from_string("<mujoco><worldbody><body name=", "world")
            with self.assertRaises(RuntimeError):
                env.attach_from_string(BALL_MJCF, "no_such_parent")
            with self.assertRaises(RuntimeError):
                env.detach_body("no_such_body")
            self.assertTrue(env.model_valid)
            self.assertEqual("ball", env.attach_from_string(BALL_MJCF, "world"))

    def test_attach_from_path(self):
        with tempfile.TemporaryDirectory() as directory:
            ball_file = Path(directory) / "ball.xml"
            ball_file.write_text(BALL_MJCF)
            with MujocoEnv(model_path=pendulum_world()) as env:
                self.assertEqual("ball", env.attach_from_path(ball_file, "world"))
                env.detach_body("ball")
                with self.assertRaisesRegex(RuntimeError, "no_such_file.xml"):
                    env.attach_from_path(Path(directory) / "no_such_file.xml", "world")
                self.assertTrue(env.model_valid)

    def test_attach_from_spec_leaves_the_callers_spec_usable(self):
        import mujoco

        spec = mujoco.MjSpec.from_string(BALL_MJCF)
        with MujocoEnv(model_path=pendulum_world()) as env:
            self.assertEqual("ball", env.attach_from_spec(spec, "world"))
            env.detach_body("ball")
            self.assertEqual("ball", env.attach_from_spec(spec, "world"))
            with self.assertRaises(TypeError):
                env.attach_from_spec("not a spec", "world")
        self.assertEqual(1, spec.compile().nbody - 1)

    def test_attach_from_spec_refuses_objects_that_are_not_an_mjspec(self):
        import mujoco

        real_spec = mujoco.MjSpec.from_string(BALL_MJCF)

        class FakeSpec:
            # A live address, so a binding that trusts `_address` would attach it instead of refusing.
            _address = real_spec._address

        with MujocoEnv(model_path=pendulum_world()) as env:
            with self.assertRaisesRegex(TypeError, "MjSpec"):
                env.attach_from_spec(FakeSpec(), "world")
            with self.assertRaisesRegex(TypeError, "MjSpec"):
                env.binding.attach_from_spec(FakeSpec(), "world")
            self.assertTrue(env.model_valid)

    def test_attach_from_spec_refuses_a_mismatched_mujoco_build(self):
        import mujoco

        spec = mujoco.MjSpec.from_string(BALL_MJCF)
        with MujocoEnv(model_path=pendulum_world()) as env:
            original_mj_version = mujoco.mj_version
            mujoco.mj_version = lambda: original_mj_version() + 1
            try:
                with self.assertRaisesRegex(RuntimeError, "version"):
                    env.attach_from_spec(spec, "world")
            finally:
                mujoco.mj_version = original_mj_version
            self.assertEqual("ball", env.attach_from_spec(spec, "world"))

    def test_attach_and_detach_need_the_admin_hash_in_eval_mode(self):
        with MujocoEnv(
            model_path=pendulum_world(), admin_hash="secret", parameters={"eval_mode": True}
        ) as env:
            with self.assertRaisesRegex(RuntimeError, "Unauthorized"):
                env.attach_from_string(BALL_MJCF, "world", "wrong")
            with self.assertRaisesRegex(RuntimeError, "Unauthorized"):
                env.attach_from_string(BALL_MJCF, "world")
            self.assertEqual("ball", env.attach_from_string(BALL_MJCF, "world", "secret"))
            with self.assertRaisesRegex(RuntimeError, "Unauthorized"):
                env.detach_body("ball", "wrong")
            env.detach_body("ball", "secret")


if __name__ == "__main__":
    if is_ros1():
        import rostest

        rostest.rosrun("mujoco_ros", "python_bindings_test", PythonBindingsTest)
    else:
        result = None
        try:
            result = unittest.main(argv=[sys.argv[0]], exit=False).result
        finally:
            shutdown_rclpy_if_needed()
        sys.exit(0 if result is not None and result.wasSuccessful() else 1)
