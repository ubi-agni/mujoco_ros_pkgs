#!/usr/bin/env python3
"""MujocoEnv on the Studio host: Studio owns model, data and stepping, Python drives the Middleware Core."""

from pathlib import Path
import sys
import tempfile
import threading
import time
import unittest

import yaml

from mujoco_nexus.ros import MujocoEnv
from mujoco_nexus.ros import RosCore
from mujoco_nexus.ros import viewer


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


FAMILY_MJCF = """<mujoco>
  <worldbody>
    <body name="upper" pos="0 0 1">
      <joint name="j1" type="hinge" axis="0 1 0" range="-1 1" stiffness="1" damping="0.1" armature="0.01"
             frictionloss="0.01"/>
      <geom name="g1" type="capsule" size="0.05 0.1" friction="1 0.01 0.001" mass="1"/>
      <site name="s1" pos="0 0 0.1" size="0.01"/>
      <camera name="c1" pos="0 0 1"/>
      <body name="lower" pos="0 0 0.3">
        <joint name="j2" type="hinge" axis="0 1 0"/>
        <geom name="g2" type="sphere" size="0.05" mass="0.5"/>
        <site name="s2" size="0.01"/>
      </body>
    </body>
  </worldbody>
  <tendon>
    <fixed name="t1" range="-1 1" limited="true">
      <joint joint="j1" coef="1"/>
      <joint joint="j2" coef="1"/>
    </fixed>
  </tendon>
  <equality>
    <joint joint1="j1" joint2="j2"/>
  </equality>
  <actuator>
    <motor name="m1" joint="j1" ctrlrange="-1 1" gear="2"/>
  </actuator>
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

    def test_import_mujoco_nexus(self):
        import mujoco_nexus
        import mujoco_nexus.ros

        self.assertEqual("mujoco_nexus.ros.mujoco_env", mujoco_nexus.ros.MujocoEnv.__module__)
        self.assertTrue(mujoco_nexus.ros.__mujoco_version__)
        for name in ("MujocoEnv", "RosCore", "viewer", "load_model_from_description"):
            self.assertTrue(hasattr(mujoco_nexus.ros, name), name)

    def test_old_pymujoco_ros_import_absent(self):
        import importlib.util

        self.assertIsNone(importlib.util.find_spec("pymujoco_ros"))
        # ROS 1 dynamic_reconfigure still generates a mujoco_ros.cfg package; only the bindings must be gone.
        with self.assertRaises(ImportError):
            from mujoco_ros import MujocoEnv as _  # noqa: F401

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
        with self.assertRaisesRegex(RuntimeError, "wait_for_xml is not supported"):
            MujocoEnv(model_path=pendulum_world(), parameters={"wait_for_xml": True})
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

    def test_EnvModelDataReadable(self):
        import mujoco
        import numpy as np

        expected = mujoco.MjModel.from_xml_path(str(pendulum_world()))
        with MujocoEnv(model_path=pendulum_world()) as env:
            model, data = env.model, env.data
            self.assertEqual(expected.nq, model.nq)
            self.assertEqual(expected.nv, model.nv)
            self.assertEqual(expected.nbody, model.nbody)
            self.assertAlmostEqual(expected.opt.timestep, model.opt.timestep)
            np.testing.assert_allclose(expected.opt.gravity, model.opt.gravity)
            np.testing.assert_allclose(expected.body_mass, model.body_mass)
            self.assertEqual((expected.nbody, 3), model.body_pos.shape)
            self.assertEqual((expected.nq,), data.qpos.shape)
            self.assertEqual(model.nq, len(data.qpos))
            self.assertGreaterEqual(data.time, 0.0)
            self.assertEqual(model.nbody, len(data.xpos))
            self.assertEqual(0, data.ncon + 0 * len(data.ctrl))
            self.assertIn("qpos", dir(data))
            # Every exposed field of both structs reads: the size tables resolve against the live struct.
            for view in (model, data, model.opt, model.stat):
                for name in dir(view):
                    getattr(view, name)
            with self.assertRaises(AttributeError):
                model.no_such_field
            # Nothing writes live memory outside a write context.
            with self.assertRaisesRegex(RuntimeError, "read-only"):
                data.time = 1.0
            with self.assertRaisesRegex(RuntimeError, "read-only"):
                model.opt.timestep = 1.0
            with self.assertRaisesRegex(RuntimeError, "read-only"):
                model.body_mass = model.body_mass * 2.0
            with self.assertRaises(ValueError):
                data.qpos[0] = 1.0

    def test_EnvModelDataRetargetAfterReload(self):
        # Attach, detach and reload each install a new Model Generation: one retarget path.
        with MujocoEnv(model_path=pendulum_world()) as env:
            model, data = env.model, env.data
            nq_before = model.nq
            generation = env.binding.model_generation
            qpos_held = data.qpos
            self.assertEqual("ball", env.attach_from_string(BALL_MJCF, "world"))
            self.assertGreater(env.binding.model_generation, generation)
            self.assertEqual(nq_before + 7, model.nq)
            self.assertEqual(model.nq, len(data.qpos))
            # An earlier read is a detached copy: read-only, and it never follows the live struct.
            self.assertFalse(qpos_held.flags.writeable)
            self.assertEqual(nq_before, len(qpos_held))
            self.assertEqual(nq_before + 7, len(data.qpos))
            self.assertGreaterEqual(data.time, 0.0)
            env.detach_body("ball")
            self.assertEqual(nq_before, model.nq)
            self.assertEqual(nq_before, len(data.qpos))
            generation = env.binding.model_generation
            env.reload()
            self.assertGreater(env.binding.model_generation, generation)
            self.assertEqual(nq_before, model.nq)
            self.assertEqual(nq_before, len(data.qpos))
            self.assertFalse(qpos_held.flags.writeable)

    def test_ResetViaPython(self):
        import numpy as np

        with MujocoEnv(model_path=pendulum_world()) as env:
            data = env.data
            initial = data.qpos.copy()
            with env.lock():
                data.qpos = initial + 0.5
            self.assertFalse(np.allclose(initial, data.qpos))
            env.reset()
            np.testing.assert_allclose(initial, data.qpos)
            np.testing.assert_allclose(0.0, data.qvel)

    def test_ReloadViaPython(self):
        import numpy as np

        with MujocoEnv(model_path=pendulum_world()) as env:
            data = env.data
            initial = data.qpos.copy()
            generation = env.binding.model_generation
            with env.lock():
                data.qpos = initial + 0.5
            env.reload()
            self.assertGreater(env.binding.model_generation, generation)
            self.assertTrue(env.model_valid)
            np.testing.assert_allclose(initial, data.qpos)
            self.assertTrue(env.step(2))

    def test_ReloadWorldWithoutSessionWarnsAndStockReloads(self):
        import os

        import mujoco

        with tempfile.TemporaryDirectory() as tmp:
            mjb = Path(tmp) / "pendulum_world.mjb"
            mujoco.mj_saveModel(mujoco.MjModel.from_xml_path(str(pendulum_world())), str(mjb))
            with MujocoEnv(model_path=mjb) as env:
                nq = env.model.nq
                generation = env.binding.model_generation
                with tempfile.TemporaryFile(mode="w+b") as captured:
                    saved = os.dup(2)
                    os.dup2(captured.fileno(), 2)
                    try:
                        env.reload_world()
                    finally:
                        os.dup2(saved, 2)
                        os.close(saved)
                    captured.seek(0)
                    log = captured.read().decode(errors="replace")
                self.assertIn("WARN", log)
                self.assertIn("stock reload", log)
                self.assertGreater(env.binding.model_generation, generation)
                self.assertEqual(nq, env.model.nq)
                self.assertTrue(env.model_valid)

    def test_ResetReloadWhilePhysicsHeldFailLoudWithoutHanging(self):
        with MujocoEnv(model_path=pendulum_world()) as env:
            holding = threading.Event()
            release = threading.Event()

            def holder():
                with env.lock():
                    holding.set()
                    release.wait(timeout=30.0)

            thread = threading.Thread(target=holder)
            thread.start()
            try:
                self.assertTrue(holding.wait(timeout=10.0))
                generation = env.binding.model_generation
                for call in (env.reset, env.reload, env.reload_world):
                    started = time.monotonic()
                    with self.assertRaisesRegex(RuntimeError, "refused"):
                        call()
                    self.assertLess(time.monotonic() - started, 10.0, "must time out, not hang")
            finally:
                release.set()
                thread.join(timeout=10.0)
            self.assertFalse(thread.is_alive())
            # An abandoned request never runs late once physics is free again.
            time.sleep(0.5)
            self.assertEqual(generation, env.binding.model_generation)
            env.reload()
            self.assertGreater(env.binding.model_generation, generation)

    def test_ReloadOfAFileThatNoLongerLoadsFailsLoudAndRecovers(self):
        import mujoco

        with tempfile.TemporaryDirectory() as tmp:
            mjb = Path(tmp) / "pendulum_world.mjb"
            model = mujoco.MjModel.from_xml_path(str(pendulum_world()))
            mujoco.mj_saveModel(model, str(mjb))
            good = mjb.read_bytes()
            with MujocoEnv(model_path=mjb) as env:
                mjb.write_bytes(b"not a model")
                with self.assertRaisesRegex(RuntimeError, "refused"):
                    env.reload()
                self.assertEqual(0, env.model.nq, "a failed load leaves Studio on an empty model")
                mjb.write_bytes(good)
                env.reload()
                self.assertTrue(env.model_valid)
                self.assertEqual(model.nq, env.model.nq)

    def test_ResetReloadRefuseWrongAdminHashInEvalMode(self):
        with MujocoEnv(
            model_path=pendulum_world(), admin_hash="secret", parameters={"eval_mode": True}
        ) as env:
            for call in (env.reset, env.reload, env.reload_world):
                with self.assertRaisesRegex(RuntimeError, "Unauthorized"):
                    call()
            env.reset(admin_hash="secret")

    def test_EnvModelDataStoresLeaveLiveStateUnchanged(self):
        with MujocoEnv(model_path=pendulum_world()) as env:
            model, data = env.model, env.data
            time_before, qpos_before = data.time, data.qpos.copy()
            timestep_before = model.opt.timestep
            for store in (
                lambda: setattr(data, "time", 99.0),
                lambda: setattr(data, "qpos", qpos_before + 1.0),
                lambda: setattr(model.opt, "timestep", 1.0),
                lambda: data.qpos.__setitem__(0, 99.0),
                lambda: data.qpos.__setitem__(slice(None), 99.0),
            ):
                with self.assertRaises((RuntimeError, ValueError)):
                    store()
            self.assertEqual(time_before, data.time)
            self.assertEqual(qpos_before.tolist(), data.qpos.tolist())
            self.assertEqual(timestep_before, model.opt.timestep)

    def test_LockWriteChangesQpos(self):
        import numpy as np

        with MujocoEnv(model_path=pendulum_world()) as env:
            data = env.data
            wanted = np.linspace(0.1, 0.1 * len(data.qpos), len(data.qpos))
            with env.lock():
                data.qpos = wanted
                np.testing.assert_array_equal(wanted, data.qpos)
                # Nothing steps while held, so the write cannot be integrated away behind the reader.
                np.testing.assert_array_equal(wanted, data.qpos)
            # Released and unlocked again: stores are refused as before.
            with self.assertRaisesRegex(RuntimeError, "read-only"):
                data.qpos = wanted

    def test_BatchEditAppliesOnCleanExit(self):
        import numpy as np

        with MujocoEnv(model_path=pendulum_world()) as env:
            data = env.data
            before = data.qpos.copy()
            wanted = before + 0.25
            with env.batch_edit():
                data.qpos = wanted
                # Staged only: live data is untouched until the clean exit.
                np.testing.assert_array_equal(before, data.qpos)
            np.testing.assert_array_equal(wanted, data.qpos)
            # Outside the batch stores are refused again.
            with self.assertRaisesRegex(RuntimeError, "env.lock"):
                data.qpos = before

    def test_BatchEditDiscardsOnException(self):
        with MujocoEnv(model_path=pendulum_world()) as env:
            data = env.data
            before = data.qpos.copy()
            with self.assertRaisesRegex(ValueError, "boom"):
                with env.batch_edit():
                    data.qpos = before + 0.25
                    raise ValueError("boom")
            self.assertEqual(before.tolist(), data.qpos.tolist())

    def test_BatchEditRejectsBadStagesAndMisuse(self):
        import numpy as np

        with MujocoEnv(model_path=pendulum_world()) as env:
            data = env.data
            before = data.qpos.copy()
            with env.batch_edit():
                with self.assertRaises(ValueError):
                    data.qpos = np.zeros(len(before) + 1)
                with self.assertRaises(ValueError):
                    data.qpos[0] = 1.0
                with self.assertRaisesRegex(RuntimeError, "env.data only"):
                    env.model.body_mass = env.model.body_mass * 2.0
                with self.assertRaisesRegex(RuntimeError, "already open"):
                    with env.batch_edit():
                        pass
                with self.assertRaisesRegex(RuntimeError, "batch_edit"):
                    with env.lock():
                        pass
            self.assertEqual(before.tolist(), data.qpos.tolist())
            with env.lock():
                with self.assertRaisesRegex(RuntimeError, "lock"):
                    with env.batch_edit():
                        pass

    def test_BatchEditBadSecondWriteLeavesLiveDataUnchanged(self):
        import numpy as np

        with MujocoEnv(model_path=pendulum_world()) as env:
            data = env.data
            qpos, qvel = data.qpos.copy(), data.qvel.copy()
            # A good write, then a NaN one: the bad one fails at its own line and the batch never applies.
            with self.assertRaises(ValueError):
                with env.batch_edit():
                    data.qpos = qpos + 0.5
                    data.qvel = np.full(len(qvel), np.nan)
            np.testing.assert_array_equal(qpos, data.qpos)
            np.testing.assert_array_equal(qvel, data.qvel)
            # Caught inside the body: the rejected write was never staged, only the good one applies.
            with env.batch_edit():
                data.qpos = qpos + 0.5
                with self.assertRaises(ValueError):
                    data.qvel = np.full(len(qvel), np.inf)
            np.testing.assert_array_equal(qpos + 0.5, data.qpos)
            np.testing.assert_array_equal(qvel, data.qvel)

    def test_BatchEditAppliesWhileSimulationRuns(self):
        import time

        with MujocoEnv(model_path=pendulum_world()) as env:
            env.unpause()
            deadline = time.monotonic() + 10.0
            while env.data.time <= 0.0:
                self.assertLess(time.monotonic(), deadline, "simulation never advanced")
                time.sleep(0.01)
            with env.batch_edit():
                env.data.time = 1000.0
            self.assertGreaterEqual(env.data.time, 1000.0)

    def test_UnlockedWriteRaises(self):
        with MujocoEnv(model_path=pendulum_world()) as env:
            qpos_before = env.data.qpos.copy()
            with self.assertRaisesRegex(RuntimeError, "env.lock"):
                env.data.qpos = qpos_before + 1.0
            with self.assertRaises(ValueError):
                env.data.qpos[0] = 1.0
            with self.assertRaisesRegex(RuntimeError, "env.lock"):
                env.model.body_mass = env.model.body_mass * 2.0
            with self.assertRaisesRegex(RuntimeError, "apply_runtime_options"):
                env.model.opt.timestep = 1.0
            self.assertEqual(len(qpos_before), len(env.data.qpos))

    def test_LockRejectsBadWrites(self):
        import numpy as np

        with MujocoEnv(model_path=pendulum_world()) as env:
            data, model = env.data, env.model
            with env.lock():
                before = data.qpos.copy()
                with self.assertRaises(ValueError):
                    data.qpos = np.zeros(len(before) + 1)
                with self.assertRaises(ValueError):
                    data.qpos = np.full(len(before), np.nan)
                with self.assertRaises(RuntimeError):
                    model.nq = 5  # a size, not a value
                with self.assertRaises(RuntimeError):
                    data.ncon = 3  # derived by the solver
                np.testing.assert_array_equal(before, data.qpos)

    def test_LockWriteModelFieldAppliesAndSurvivesRelease(self):
        import numpy as np

        with MujocoEnv(model_path=pendulum_world()) as env:
            mass = env.model.body_mass
            with env.lock():
                env.model.body_mass = mass * 0.5
                np.testing.assert_allclose(mass * 0.5, env.model.body_mass)
            np.testing.assert_allclose(mass * 0.5, env.model.body_mass)

    def test_LockedModelEditSurvivesAttach(self):
        import numpy as np

        with MujocoEnv(model_path=pendulum_world()) as env:
            mass = env.model.body_mass.copy()
            with env.lock():
                env.model.body_mass = mass * 0.5
            self.assertEqual("ball", env.attach_from_string(BALL_MJCF, "world"))
            np.testing.assert_allclose(mass * 0.5, env.model.body_mass[: len(mass)])

    def test_LockedModelEditIsDiscardedByAStockReloadWorld(self):
        # Without a description-bundle session reload_world() is a stock reload. The refusal while an edit is
        # pending applies to a bundle session; studio_reload_world_test covers it against a real one.
        import numpy as np

        with MujocoEnv(model_path=pendulum_world()) as env:
            mass = env.model.body_mass.copy()
            with env.lock():
                env.model.body_mass = mass * 0.5
            np.testing.assert_allclose(mass * 0.5, env.model.body_mass)
            env.reload_world()
            np.testing.assert_allclose(mass, env.model.body_mass)

    def test_ModelOptionsAreReadOnlyAndRouteThroughRuntimeOptions(self):
        with MujocoEnv(model_path=pendulum_world()) as env:
            timestep = env.model.opt.timestep
            with env.lock():
                for name, value in (
                    ("timestep", 0.0),
                    ("timestep", -1.0),
                    ("integrator", 99),
                    ("iterations", 0),
                ):
                    with self.assertRaisesRegex(RuntimeError, "apply_runtime_options"):
                        setattr(env.model.opt, name, value)
                with self.assertRaisesRegex(RuntimeError, "read-only"):
                    env.model.opt = env.model.opt
            self.assertEqual(timestep, env.model.opt.timestep)
            with self.assertRaisesRegex(ValueError, "timestep"):
                env.apply_runtime_options({"timestep": 0.0})
            self.assertEqual(timestep, env.model.opt.timestep)

    def test_AppliedRuntimeOptionSurvivesAttach(self):
        with MujocoEnv(model_path=pendulum_world()) as env:
            env.apply_runtime_options({"timestep": 0.0005})
            self.assertAlmostEqual(0.0005, env.model.opt.timestep)
            self.assertEqual("ball", env.attach_from_string(BALL_MJCF, "world"))
            self.assertAlmostEqual(0.0005, env.model.opt.timestep)
            self.assertAlmostEqual(0.0005, env.runtime_options.timestep)

    def test_LockWriteOnlyReachesDocumentedFields(self):
        import numpy as np

        with MujocoEnv(model_path=pendulum_world()) as env:
            model, data = env.model, env.data
            before = {
                "plugin_data": data.plugin_data.copy(),
                "xpos": data.xpos.copy(),
                "qacc": data.qacc.copy(),
                "parentid": model.body_parentid.copy(),
                "jnt_type": model.jnt_type.copy(),
            }
            with env.lock():
                for view, name, value in (
                    (data, "plugin_data", before["plugin_data"]),
                    (data, "xpos", before["xpos"]),
                    (data, "qacc", before["qacc"]),
                    (model, "body_parentid", before["parentid"]),
                    (model, "jnt_type", before["jnt_type"]),
                    (model.stat, "extent", 1.0),
                ):
                    with self.assertRaises(RuntimeError, msg=name):
                        setattr(view, name, value)
            np.testing.assert_array_equal(before["xpos"], data.xpos)
            np.testing.assert_array_equal(before["parentid"], model.body_parentid)

    def test_LockedModelParameterFamiliesSurviveARecompile(self):
        # Every family the docs name as writable must reach the next recompile; otherwise a write is lost silently.
        import numpy as np

        families = {
            "body": "pos quat ipos iquat mass inertia user",
            "geom": "size pos quat friction solref solimp margin gap rgba user",
            "site": "pos quat size rgba user",
            "jnt": "pos axis stiffness range solref solimp margin user",
            "dof": "armature damping frictionloss solref solimp",
            "actuator": "gear gainprm biasprm dynprm ctrlrange forcerange actrange user",
            "tendon": "stiffness damping frictionloss range lengthspring width margin solref_lim solimp_lim "
            "solref_fri solimp_fri user",
            "eq": "data solref solimp",
            "cam": "pos quat fovy user",
        }
        names = [
            f"{family}_{field}" for family, fields in families.items() for field in fields.split()
        ]
        names.append("qpos_spring")

        def changed(name, old):
            if name.endswith("quat"):
                new = old + np.array([0.1, 0.0, 0.2, 0.0])
                return new / np.linalg.norm(new, axis=-1, keepdims=True)
            if name == "jnt_axis":
                new = old + np.array([0.1, 0.0, 0.0])
                return new / np.linalg.norm(new, axis=-1, keepdims=True)
            return old * 0.9 + 0.001

        with tempfile.TemporaryDirectory() as tmp:
            world = Path(tmp) / "family_world.xml"
            world.write_text(FAMILY_MJCF)
            with MujocoEnv(model_path=world) as env:
                model = env.model
                expected = {}
                with env.lock():
                    for name in names:
                        old = getattr(model, name)
                        if old.size == 0:
                            continue
                        expected[name] = np.asarray(changed(name, old), dtype=old.dtype)
                        if name.startswith("body_"):
                            expected[name][0] = old[
                                0
                            ]  # the world body is fixed: Studio refuses a changed pose
                        setattr(model, name, expected[name])
                self.assertGreater(len(expected), 30, "the test world must exercise most families")
                self.assertEqual("ball", env.attach_from_string(BALL_MJCF, "world"))
                lost = []
                for name, value in expected.items():
                    actual = getattr(model, name)[: len(value)]
                    if not np.allclose(value, actual, rtol=1e-5, atol=1e-6):
                        lost.append(name)
                self.assertEqual([], lost, "written fields that a recompile discarded")

    def test_StepInsideLockFailsLoud(self):
        with MujocoEnv(model_path=pendulum_world()) as env:
            env.pause()
            with env.lock():
                started = time.monotonic()
                with self.assertRaisesRegex(RuntimeError, "inside `with env.lock"):
                    env.step(1)
                self.assertLess(time.monotonic() - started, 2.0, "must fail at once, not hang")
            # The refusal left the host usable.
            self.assertTrue(env.step(1))

    def test_StepWhileAnotherThreadHoldsPhysicsFailsLoud(self):
        with MujocoEnv(model_path=pendulum_world()) as env:
            env.pause()
            holding = threading.Event()
            release = threading.Event()

            def holder():
                with env.lock():
                    holding.set()
                    release.wait(timeout=30.0)

            thread = threading.Thread(target=holder)
            thread.start()
            try:
                self.assertTrue(holding.wait(timeout=10.0))
                started = time.monotonic()
                with self.assertRaisesRegex(RuntimeError, "another thread"):
                    env.step(1)
                self.assertLess(time.monotonic() - started, 2.0, "must fail at once, not hang")
            finally:
                release.set()
                thread.join(timeout=10.0)
            self.assertFalse(thread.is_alive())
            self.assertTrue(env.step(1))

    def test_LockExitFromAnotherThreadRaisesAndKeepsTheHold(self):
        with MujocoEnv(model_path=pendulum_world()) as env:
            lock = env.lock()
            lock.__enter__()
            errors = []

            def wrong_exit():
                try:
                    lock.__exit__(None, None, None)
                except RuntimeError as error:
                    errors.append(error)

            thread = threading.Thread(target=wrong_exit)
            thread.start()
            thread.join(timeout=10.0)
            self.assertFalse(thread.is_alive())
            self.assertEqual(1, len(errors))
            self.assertIn("thread that took it", str(errors[0]))
            # Still held by its owner, who can release it.
            with self.assertRaisesRegex(RuntimeError, "inside `with env.lock"):
                env.step(1)
            lock.__exit__(None, None, None)
            self.assertTrue(env.step(1))

    def test_LockPreventsStepProgress(self):
        import time

        with MujocoEnv(model_path=pendulum_world()) as env:
            env.unpause()
            deadline = time.monotonic() + 10.0
            while env.data.time <= 0.0:
                self.assertLess(time.monotonic(), deadline, "simulation never advanced")
                time.sleep(0.01)
            with env.lock():
                held = env.data.time
                time.sleep(0.5)
                self.assertEqual(held, env.data.time)
            deadline = time.monotonic() + 10.0
            while env.data.time <= held:
                self.assertLess(
                    time.monotonic(), deadline, "simulation did not resume after lock()"
                )
                time.sleep(0.01)

    def test_LockPhysicsWaitTimeoutLoud(self):
        with MujocoEnv(model_path=pendulum_world()) as env:
            holding = threading.Event()
            release = threading.Event()

            def holder():
                with env.lock():
                    holding.set()
                    release.wait(timeout=30.0)

            thread = threading.Thread(target=holder)
            thread.start()
            try:
                self.assertTrue(holding.wait(timeout=10.0))
                # Physics is parked inside the first hold, so a second one can never start.
                with self.assertRaisesRegex(RuntimeError, "Timed out"):
                    with env.lock():
                        self.fail("a second hold must not be granted")
            finally:
                release.set()
                thread.join(timeout=10.0)
            self.assertFalse(thread.is_alive())
            with env.lock():
                self.assertGreaterEqual(env.data.time, 0.0)

    def test_LockReleasedByShutdown(self):
        env = MujocoEnv(model_path=pendulum_world())
        lock = env.lock()
        lock.__enter__()
        env.shutdown()
        lock.__exit__(None, None, None)

    def test_EnvModelDataFailLoudAfterShutdown(self):
        env = MujocoEnv(model_path=pendulum_world())
        model, data = env.model, env.data
        self.assertGreater(model.nq, 0)
        env.shutdown()
        for read in (lambda: model.nq, lambda: data.time, lambda: model.opt.timestep):
            with self.assertRaisesRegex(RuntimeError, "not running"):
                read()

    def test_EnvModelDataUnsupportedFieldRaises(self):
        with MujocoEnv(model_path=pendulum_world()) as env:
            with self.assertRaises(NotImplementedError):
                env.data.contact
            self.assertNotIn("contact", dir(env.data))
            with self.assertRaises(AttributeError):
                env.model.vis  # not exposed: not even named

    def test_EnvModelDataReadsDuringAttachDetachStress(self):
        with MujocoEnv(model_path=pendulum_world()) as env:
            model, data = env.model, env.data
            nq = model.nq
            stop = threading.Event()
            failures = []
            reads = [0]

            def reader():
                while not stop.is_set():
                    try:
                        # Cross-attribute reads may straddle a generation; each value must still be one
                        # generation's own.
                        self.assertIn(model.nq, (nq, nq + 7))
                        self.assertIn(len(data.qpos), (nq, nq + 7))
                        self.assertGreaterEqual(data.time, 0.0)
                        reads[0] += 1
                    except RuntimeError:
                        pass  # loud refusal (e.g. no model bound mid-swap) is acceptable
                    except BaseException as error:  # noqa: B902
                        failures.append(error)
                        return

            thread = threading.Thread(target=reader)
            thread.start()
            try:
                for _ in range(20):
                    self.assertEqual("ball", env.attach_from_string(BALL_MJCF, "world"))
                    env.detach_body("ball")
            finally:
                stop.set()
                thread.join(timeout=30.0)
            self.assertFalse(thread.is_alive(), "reader hung")
            self.assertEqual([], failures)
            self.assertGreater(reads[0], 0)
            self.assertEqual(nq, model.nq)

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
