#! /usr/bin/env python

# Copyright (c) 2018, Rethink Robotics Inc.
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
import time

import rclpy
from intera_core_msgs.msg import InteractionControlCommand
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, ReliabilityPolicy

import intera_interface

from .interaction_options import InteractionOptions

try:
    # Raised by rclpy Rate/shutdown handling; guarded in case the symbol
    # is unavailable in a given distro.
    from rclpy.exceptions import ROSInterruptException
except ImportError:  # pragma: no cover

    class ROSInterruptException(Exception):
        pass


class InteractionPublisher(object):
    """
    ROS publisher for sending command messages to robot
    """

    def __init__(self, node: Node):
        """
        Constructor - creates a publisher for interaction_control_command
        Note, that the program may need to sleep for 0.5 seconds before the
        publisher is established.
        """
        self._node = node

        qos = rclpy.QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.pub = self._node.create_publisher(
            InteractionControlCommand, '/robot/limb/right/interaction_control_command', qos
        )

        self.enable = intera_interface.RobotEnable(self._node)

    def send_command(self, msg, pub_rate):
        """
        @param msg: either an InteractionControlCommand message or
                    InteractionOptions object to be published
        @param pub_rate: the rate in Hz to publish the command

        Note that this function is blocking for non-zero pub_rates until
        the node is shutdown (e.g. via cntl+c) or the robot is disabled.
        A pub_rate of zero will publish the function once and return.
        """

        if pub_rate < 0:
            self._node.get_logger().error('Invalid publish rate!')

        if isinstance(msg, InteractionOptions):
            msg = msg.to_msg()

        if pub_rate == 0:
            self.pub.publish(msg)
            return

        period = 1.0 / pub_rate

        try:
            self.pub.publish(msg)
            while rclpy.ok() and self.enable.state().enabled:
                deadline = self._node.get_clock().now() + Duration(seconds=period)

                while rclpy.ok() and self._node.get_clock().now() < deadline:
                    if not self.enable.state().enabled:
                        break
                    rclpy.spin_once(self._node, timeout_sec=0.05)
                if not self.enable.state().enabled:
                    break
                self.pub.publish(msg)
        except (KeyboardInterrupt, ROSInterruptException):
            self._node.get_logger().error('Keyboard interrupt detected from the user.Exiting the node...')
        finally:
            self.send_position_mode_cmd()

    def send_position_mode_cmd(self):
        """
        Send a message to put the robot back into position mode
        """
        position_mode = InteractionOptions(self._node)
        position_mode.set_interaction_control_active(False)
        self.pub.publish(position_mode.to_msg())
        self._node.get_logger().info('Sending position command')
        time.sleep(0.5)
