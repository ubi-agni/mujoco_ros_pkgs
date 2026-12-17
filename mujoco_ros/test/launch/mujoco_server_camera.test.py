"""Starts the Studio-hosted mujoco_server with offscreen rendering and checks a model camera's Image and TF.

The host renders the camera only while it has a subscriber, beside Studio's own window context.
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
from sensor_msgs.msg import Image
from tf2_msgs.msg import TFMessage

STARTUP_TIMEOUT_S = 30.0
IMAGE_TOPIC = '/mujoco_server/cameras/overview/rgb/image_raw'


def generate_test_description():
    server = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('mujoco_ros'), 'launch', 'launch_server.launch.xml'
            )
        ),
        launch_arguments={
            'modelfile': LaunchConfiguration('modelfile'),
            'unpause': 'true',
            'headless': 'true',
            'render_offscreen': 'true',
            'use_sim_time': 'false',
        }.items(),
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument('studio_home'),
            DeclareLaunchArgument('modelfile'),
            # Studio persists its settings in $HOME/.mujoco.ini.
            SetEnvironmentVariable('HOME', LaunchConfiguration('studio_home')),
            server,
            launch_testing.actions.ReadyToTest(),
        ]
    )


class TestMujocoServerCamera(unittest.TestCase):
    def test_camera_publishes_image_and_tf(self, proc_info, proc_output):
        proc_output.assertWaitFor(
            '[mujoco_server] ready', timeout=STARTUP_TIMEOUT_S, stream='stdout'
        )
        rclpy.init()
        node = rclpy.create_node('mujoco_server_camera_probe')
        try:
            images = []
            parents = {}
            node.create_subscription(Image, IMAGE_TOPIC, images.append, 1)

            def on_tf(msg):
                for transform in msg.transforms:
                    parents[transform.child_frame_id] = transform.header.frame_id

            node.create_subscription(
                TFMessage,
                '/tf_static',
                on_tf,
                QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL),
            )
            deadline = time.monotonic() + STARTUP_TIMEOUT_S
            while (
                len(images) < 2 or 'overview_optical_frame' not in parents
            ) and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
        finally:
            node.destroy_node()
            rclpy.shutdown()

        exited = [info for info in proc_info if isinstance(info, ProcessExited)]
        self.assertFalse(exited, f'server exited while publishing: {exited}')
        self.assertGreaterEqual(len(images), 2, f'fewer than two images on {IMAGE_TOPIC}')
        image = images[-1]
        self.assertEqual(image.encoding, 'rgb8')
        self.assertEqual((image.width, image.height), (16, 12))
        self.assertEqual(len(image.data), 16 * 12 * 3)
        self.assertEqual(image.header.frame_id, 'overview_optical_frame')
        stamps = [msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec for msg in images]
        self.assertEqual(stamps, sorted(stamps), 'image stamps went backwards')
        self.assertEqual(parents.get('overview_link'), 'world')
        self.assertEqual(parents.get('overview_optical_frame'), 'overview_link')


@launch_testing.post_shutdown_test()
class TestMujocoServerCameraExit(unittest.TestCase):
    def test_exit_code(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
