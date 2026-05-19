#!/usr/bin/env python

# Copyright (c) 2013-2018, Rethink Robotics Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import argparse
import random
import time

import rclpy
from rclpy.node import Node

import intera_interface


class Wobbler(object):
    def __init__(self, node: Node):
        """
        'Wobbles' the head
        """
        self._done = False
        self._node = node
        self._head = intera_interface.Head(self._node)

        # verify robot is enabled
        print('Getting robot state... ')
        self._rs = intera_interface.RobotEnable(self._node)
        self._init_state = self._rs.state().enabled
        print('Enabling robot... ')
        self._rs.enable()
        print('Running. Ctrl-c to quit')

    def clean_shutdown(self):
        """
        Exits example cleanly by moving head to neutral position and
        maintaining start state
        """
        print('\nExiting example...')
        if self._done:
            self.set_neutral()

    def set_neutral(self):
        """
        Sets the head back into a neutral pose
        """
        self._head.set_pan(0.0, timeout=0)

    def wobble(self):
        self.set_neutral()
        """
        Performs the wobbling
        """
        self.set_neutral()

        command_rate = self._node.create_rate(1)
        control_rate = self._node.create_rate(100)

        start = time.time()

        while rclpy.ok() and (time.time() - start < 10.0):
            angle = random.uniform(-2.0, 0.95)
            while rclpy.ok() and not (abs(self._head.pan() - angle) <= intera_interface.HEAD_PAN_ANGLE_TOLERANCE):
                self._head.set_pan(angle, speed=0.3, timeout=0)
                control_rate.sleep()
            command_rate.sleep()

        self._done = True
        rclpy.shutdown()


def main():
    """RSDK Head Example: Wobbler

    Nods the head and pans side-to-side towards random angles.
    Demonstrates the use of the intera_interface.Head class.
    """
    arg_fmt = argparse.RawDescriptionHelpFormatter
    parser = argparse.ArgumentParser(formatter_class=arg_fmt, description=main.__doc__)
    parser.parse_args()

    print('Initializing node... ')

    rclpy.init()
    node = rclpy.create_node('sdk_head_wobbler')

    wobbler = Wobbler(node)
    print('Wobbling... ')

    try:
        wobbler.wobble()
    finally:
        wobbler.clean_shutdown()
    print('Done.')


if __name__ == '__main__':
    main()
