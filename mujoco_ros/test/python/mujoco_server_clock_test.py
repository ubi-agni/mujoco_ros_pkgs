#!/usr/bin/env python3
"""Checks /clock of the Studio-hosted ROS One mujoco_server started by mujoco_server.test.

Unpaused, every Studio step pushes its sim time, so /clock advances. Started paused, Studio takes no
step and /clock stays at the zero announced once the model is loaded. Either way the server must
still be running after the observation window.
"""

import argparse
import sys
import time
import unittest

import rosnode
import rospy
import rostest
from rosgraph_msgs.msg import Clock

STARTUP_TIMEOUT_S = 30.0
# Long enough for an unpaused pendulum to step many times; a paused one must not step at all.
OBSERVE_S = 2.0

UNPAUSE = True


class TestMujocoServerClock(unittest.TestCase):
    def test_clock_follows_studio_stepping(self):
        stamps = []
        sub = rospy.Subscriber('/clock', Clock, lambda msg: stamps.append(msg.clock.to_sec()))
        try:
            deadline = time.monotonic() + STARTUP_TIMEOUT_S
            while not stamps and time.monotonic() < deadline:
                time.sleep(0.05)
            self.assertTrue(stamps, f'no /clock within {STARTUP_TIMEOUT_S}s')
            time.sleep(OBSERVE_S)
        finally:
            sub.unregister()

        self.assertTrue(
            rosnode.rosnode_ping('/mujoco_server', max_count=1),
            'server is not running after the observation window',
        )
        received = list(stamps)
        self.assertEqual(received, sorted(received), 'sim time went backwards')
        if UNPAUSE:
            self.assertGreater(len(set(received)), 1, f'/clock did not advance: {received}')
            self.assertGreater(received[-1], 0.0)
        else:
            self.assertEqual(set(received), {0.0}, 'a paused start must not step')


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--unpause', choices=['true', 'false'], required=True)
    args, _ = parser.parse_known_args(rospy.myargv(sys.argv)[1:])
    UNPAUSE = args.unpause == 'true'
    rospy.init_node('mujoco_server_clock_probe')
    rostest.rosrun('mujoco_ros', 'mujoco_server_clock', TestMujocoServerClock)
