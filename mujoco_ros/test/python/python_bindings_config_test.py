#!/usr/bin/env python3

from pathlib import Path
import sys
import unittest

from mujoco_nexus.ros import MujocoEnv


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


try:
    from python_bindings_test import shutdown_rclpy_if_needed
except ImportError:

    def shutdown_rclpy_if_needed():
        try:
            import rclpy
        except ImportError:
            return
        if rclpy.ok():
            rclpy.shutdown()


class PythonBindingsConfigTest(unittest.TestCase):
    def test_python_plugin_config_loads_test_plugin(self):
        model_path = get_package_share_directory("mujoco_ros") / "assets" / "pendulum_world.xml"
        plugin_config = [
            {
                "type": "mujoco_nexus_ros/TestPlugin",
                "example_param": 0.0,
            }
        ]

        with MujocoEnv(model_path=model_path, plugin_config=plugin_config) as env:
            self.assertEqual(1, len(env.plugins))
            self.assertEqual(1, len(env.plugin_names))
            self.assertEqual("mujoco_nexus_ros/TestPlugin", env.plugins[0].type)
            self.assertEqual("mujoco_nexus_ros/TestPlugin", env.plugin_stats[0].type)


if __name__ == "__main__":
    if is_ros1():
        import rostest

        rostest.rosrun("mujoco_ros", "python_bindings_config_test", PythonBindingsConfigTest)
    else:
        result = None
        try:
            result = unittest.main(argv=[sys.argv[0]], exit=False).result
        finally:
            shutdown_rclpy_if_needed()
        sys.exit(0 if result is not None and result.wasSuccessful() else 1)
