#!/usr/bin/env python3
"""Checks what the Studio-hosted ROS One mujoco_server publishes beyond /clock.

--check camera: with render_offscreen, the model camera `overview` publishes rgb images and the
`world -> overview_link -> overview_optical_frame` static TF.
--check plugins: the configured test plugin reports its first Control callback.
"""

import argparse
import sys
import time
import unittest

import rosnode
import rospy
import rostest
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image
from tf2_msgs.msg import TFMessage

STARTUP_TIMEOUT_S = 30.0
IMAGE_TOPIC = '/mujoco_server/cameras/overview/rgb/image_raw'
CONTROL_TOPIC = '/mujoco_server/test_plugin/control_ran'


def wait_for(condition, timeout=STARTUP_TIMEOUT_S):
    deadline = time.monotonic() + timeout
    while not condition() and time.monotonic() < deadline:
        time.sleep(0.05)
    return condition()


class TestMujocoServerCamera(unittest.TestCase):
    def test_camera_publishes_image_and_tf(self):
        images = []
        parents = {}

        def on_tf(msg):
            for transform in msg.transforms:
                parents[transform.child_frame_id] = transform.header.frame_id

        image_sub = rospy.Subscriber(IMAGE_TOPIC, Image, images.append, queue_size=1)
        tf_sub = rospy.Subscriber('/tf_static', TFMessage, on_tf)
        try:
            wait_for(lambda: len(images) >= 2 and 'overview_optical_frame' in parents)
        finally:
            image_sub.unregister()
            tf_sub.unregister()

        self.assertTrue(
            rosnode.rosnode_ping('/mujoco_server', max_count=1), 'server is not running'
        )
        self.assertGreaterEqual(len(images), 2, f'fewer than two images on {IMAGE_TOPIC}')
        image = images[-1]
        self.assertEqual(image.encoding, 'rgb8')
        self.assertEqual((image.width, image.height), (16, 12))
        self.assertEqual(len(image.data), 16 * 12 * 3)
        self.assertEqual(image.header.frame_id, 'overview_optical_frame')
        stamps = [msg.header.stamp.to_nsec() for msg in images]
        self.assertEqual(stamps, sorted(stamps), 'image stamps went backwards')
        self.assertEqual(parents.get('overview_link'), 'world')
        self.assertEqual(parents.get('overview_optical_frame'), 'overview_link')


class TestMujocoServerPlugins(unittest.TestCase):
    def test_configured_plugin_runs_control(self):
        controls = []
        sub = rospy.Subscriber(CONTROL_TOPIC, Clock, controls.append)
        try:
            wait_for(lambda: controls)
        finally:
            sub.unregister()

        self.assertTrue(
            rosnode.rosnode_ping('/mujoco_server', max_count=1), 'server is not running'
        )
        self.assertTrue(
            controls, f'the configured plugin never reported a Control callback on {CONTROL_TOPIC}'
        )


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--check', choices=['camera', 'plugins'], required=True)
    args, _ = parser.parse_known_args(rospy.myargv(sys.argv)[1:])
    rospy.init_node('mujoco_server_studio_probe')
    if args.check == 'camera':
        rostest.rosrun('mujoco_ros', 'mujoco_server_camera', TestMujocoServerCamera)
    else:
        rostest.rosrun('mujoco_ros', 'mujoco_server_plugins', TestMujocoServerPlugins)
