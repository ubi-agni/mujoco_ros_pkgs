"""Starts the Studio-hosted mujoco_server through launch_server.launch.xml and checks /clock.

Unpaused, every Studio step pushes its sim time, so /clock advances. Started paused, Studio takes no
step and /clock stays at the zero announced once the model is loaded. Either way the server must be
ready, still running after the observation window, and exit cleanly on shutdown.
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
# Long enough for an unpaused pendulum to step many times; a paused one must not step at all.
OBSERVE_S = 2.0


@launch_testing.parametrize('unpause', ['true', 'false'])
def generate_test_description(unpause):
    share = get_package_share_directory('mujoco_ros')
    server = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(os.path.join(share, 'launch', 'launch_server.launch.xml')),
        launch_arguments={
            'modelfile': os.path.join(share, 'assets', 'pendulum_world.xml'),
            'unpause': unpause,
            'headless': 'true',
            'use_sim_time': 'false',
        }.items(),
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument('studio_home'),
            # Studio persists its settings in $HOME/.mujoco.ini.
            SetEnvironmentVariable('HOME', LaunchConfiguration('studio_home')),
            server,
            launch_testing.actions.ReadyToTest(),
        ]
    )


class TestMujocoServerClock(unittest.TestCase):
    def test_clock_follows_studio_stepping(self, proc_info, proc_output, unpause):
        proc_output.assertWaitFor(
            '[mujoco_server] ready', timeout=STARTUP_TIMEOUT_S, stream='stdout'
        )
        # The launch file keeps /clock monotonic unless sim_time_rewind is set.
        proc_output.assertWaitFor('sim_time_rewind disabled', timeout=1.0, stream='stdout')
        rclpy.init()
        node = rclpy.create_node('mujoco_server_clock_probe')
        try:
            stamps = []
            node.create_subscription(
                Clock,
                '/clock',
                lambda msg: stamps.append(msg.clock.sec + msg.clock.nanosec * 1e-9),
                QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL),
            )
            deadline = time.monotonic() + STARTUP_TIMEOUT_S
            while not stamps and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
            self.assertTrue(stamps, f'no /clock within {STARTUP_TIMEOUT_S}s')

            observe_until = time.monotonic() + OBSERVE_S
            while time.monotonic() < observe_until:
                rclpy.spin_once(node, timeout_sec=0.05)
        finally:
            node.destroy_node()
            rclpy.shutdown()

        exited = [info for info in proc_info if isinstance(info, ProcessExited)]
        self.assertFalse(exited, f'server exited during the observation window: {exited}')
        self.assertEqual(stamps, sorted(stamps), 'sim time went backwards')
        if unpause == 'true':
            self.assertGreater(len(set(stamps)), 1, f'/clock did not advance: {stamps}')
            self.assertGreater(stamps[-1], 0.0)
        else:
            self.assertEqual(set(stamps), {0.0}, 'a paused start must not step')


@launch_testing.post_shutdown_test()
class TestMujocoServerExit(unittest.TestCase):
    def test_exit_code(self, proc_info, unpause):
        launch_testing.asserts.assertExitCodes(proc_info)
