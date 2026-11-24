"""Starts the Studio-hosted mujoco_server with a configured MujocoPlugins entry and checks it runs.

The test plugin publishes the sim time of its first Control callback, so a message proves that the server
loaded the plugin through pluginlib and that Studio stepping dispatches Control to it.
"""

import os
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.events.process import ProcessExited
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from rosgraph_msgs.msg import Clock

STARTUP_TIMEOUT_S = 30.0
CONTROL_TOPIC = '/mujoco_server/test_plugin/control_ran'


def generate_test_description():
    share = get_package_share_directory('mujoco_ros')
    server = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(os.path.join(share, 'launch', 'launch_server.launch.xml')),
        launch_arguments={
            'modelfile': os.path.join(share, 'assets', 'pendulum_world.xml'),
            'unpause': 'true',
            'headless': 'true',
            'use_sim_time': 'false',
            'mujoco_plugin_config': LaunchConfiguration('plugin_config'),
        }.items(),
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument('studio_home'),
            DeclareLaunchArgument('plugin_config'),
            # Studio persists its settings in $HOME/.mujoco.ini.
            SetEnvironmentVariable('HOME', LaunchConfiguration('studio_home')),
            server,
            launch_testing.actions.ReadyToTest(),
        ]
    )


class TestMujocoServerPlugins(unittest.TestCase):
    def test_configured_plugin_runs_control(self, proc_info, proc_output):
        proc_output.assertWaitFor(
            '[mujoco_server] ready', timeout=STARTUP_TIMEOUT_S, stream='stdout'
        )
        rclpy.init()
        node = rclpy.create_node('mujoco_server_plugin_probe')
        try:
            controls = []
            node.create_subscription(
                Clock,
                CONTROL_TOPIC,
                controls.append,
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
            )
            deadline = time.monotonic() + STARTUP_TIMEOUT_S
            while not controls and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
        finally:
            node.destroy_node()
            rclpy.shutdown()

        exited = [info for info in proc_info if isinstance(info, ProcessExited)]
        self.assertFalse(exited, f'server exited: {exited}')
        self.assertTrue(
            controls, f'the configured plugin never reported a Control callback on {CONTROL_TOPIC}'
        )


@launch_testing.post_shutdown_test()
class TestMujocoServerPluginsExit(unittest.TestCase):
    def test_exit_code(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
