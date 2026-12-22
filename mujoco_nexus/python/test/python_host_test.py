"""The ROS-free `mujoco_nexus.MujocoEnv`: a headless Studio host in this process, driven through the Control API gate.

Runs without any ROS environment; the test fails when a ROS module gets imported.
"""

import os
import sys
import tempfile
import unittest

MODEL = """<mujoco>
  <option timestep="0.002"/>
  <worldbody>
    <light pos="0 0 3"/>
    <geom type="plane" size="2 2 .1"/>
    <body name="pendulum" pos="0 0 1">
      <joint name="hinge" type="hinge" axis="0 1 0"/>
      <geom type="capsule" fromto="0 0 0 0 0 -.5" size=".03"/>
    </body>
  </worldbody>
</mujoco>
"""

BALL = """<mujoco>
  <worldbody>
    <body name="ball" pos="0 0 2"><freejoint/><geom type="sphere" size=".1"/></body>
  </worldbody>
</mujoco>
"""


class PythonHostTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls._dir = tempfile.TemporaryDirectory()
        cls.model_path = os.path.join(cls._dir.name, "pendulum.xml")
        with open(cls.model_path, "w", encoding="utf-8") as stream:
            stream.write(MODEL)
        # Studio keeps its settings under $HOME.
        os.environ["HOME"] = cls._dir.name

    @classmethod
    def tearDownClass(cls):
        cls._dir.cleanup()

    def env(self, **kwargs):
        from mujoco_nexus import MujocoEnv

        return MujocoEnv(self.model_path, headless=True, **kwargs)

    def test_imports_no_ros(self):
        import mujoco_nexus  # noqa: F401

        _ = mujoco_nexus.MujocoEnv
        ros = [
            name
            for name in sys.modules
            if name.split(".")[0] in ("rclpy", "rospy", "rclcpp", "_mujoco_nexus_ros")
        ]
        self.assertEqual([], ros)

    def test_starts_paused_and_steps(self):
        with self.env() as env:
            self.assertTrue(env.model_valid)
            self.assertFalse(env.is_running)
            self.assertTrue(env.step(10))
            self.assertAlmostEqual(0.02, env.data.time, places=6)
            self.assertEqual(1, env.model.nq)

    def test_pause_rt_factor_and_gravity(self):
        with self.env() as env:
            self.assertTrue(env.unpause())
            self.assertTrue(env.is_running)
            self.assertTrue(env.pause())
            self.assertFalse(env.is_running)
            self.assertTrue(env.set_rt_factor(0.5))
            for invalid in (-1.0, float("nan")):
                with self.assertRaises(ValueError):
                    env.set_rt_factor(invalid)
            self.assertTrue(env.set_gravity([0.0, 0.0, -3.21]))
            self.assertEqual([0.0, 0.0, -3.21], list(env.get_gravity()))
            with self.assertRaises(ValueError):
                env.set_gravity([0.0, -1.0])

    def test_eval_mode_needs_the_admin_hash(self):
        with self.env(admin_hash="secret", eval_mode=True) as env:
            self.assertTrue(env.settings.eval_mode)
            self.assertFalse(env.set_gravity([0.0, 0.0, -1.0], "wrong"))
            self.assertTrue(env.set_gravity([0.0, 0.0, -1.0], "secret"))
            with self.assertRaisesRegex(RuntimeError, "Unauthorized"):
                env.reset("wrong")
            env.reset("secret")

    def test_attach_and_detach_round_trip(self):
        with self.env() as env:
            self.assertEqual("ball", env.attach_from_string(BALL, "world"))
            with self.assertRaises(RuntimeError):
                env.attach_from_string(BALL, "world")
            self.assertEqual(8, env.model.nq)
            env.detach_body("ball")
            self.assertEqual(1, env.model.nq)
            with self.assertRaises(RuntimeError):
                env.detach_body("ball")

    def test_lock_edits_and_batch_edit(self):
        with self.env() as env:
            with env.lock():
                env.data.qpos = [0.5]
                self.assertAlmostEqual(0.5, float(env.data.qpos[0]))
            with env.batch_edit():
                env.data.qpos = [0.25]
            self.assertAlmostEqual(0.25, float(env.data.qpos[0]))

    def test_reset_and_reload_keep_the_env_usable(self):
        with self.env() as env:
            with env.lock():
                env.data.qpos = [0.5]
            env.reset()
            self.assertEqual(0.0, float(env.data.qpos[0]))
            env.reload()
            self.assertTrue(env.model_valid)

    def test_one_env_per_process_and_calls_after_shutdown(self):
        env = self.env()
        try:
            with self.assertRaisesRegex(RuntimeError, "only one MujocoEnv"):
                self.env()
            binding = env.binding
        finally:
            env.shutdown()
        with self.assertRaisesRegex(RuntimeError, "not running"):
            binding.step(1)
        with self.assertRaisesRegex(RuntimeError, "not running"):
            binding.toggle_paused(False)
        again = self.env()
        again.shutdown()

    def test_missing_model_is_refused(self):
        from mujoco_nexus import MujocoEnv

        with self.assertRaises(FileNotFoundError):
            MujocoEnv(os.path.join(self._dir.name, "missing.xml"), headless=True)

    def test_a_bare_host_has_no_plugins(self):
        with self.env() as env:
            self.assertEqual([], env.plugin_names)
            self.assertEqual("", env.handle_namespace)


if __name__ == "__main__":
    unittest.main()
