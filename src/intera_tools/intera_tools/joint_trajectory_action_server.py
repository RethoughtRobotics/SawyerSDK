#!/usr/bin/env python3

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

"""
Intera SDK Joint Trajectory Controller
    Unlike other robots running ROS, this is not a Motor Controller plugin,
    but a regular node using the SDK interface.
"""

import argparse
import sys

import rclpy
from intera_joint_trajectory_action.joint_trajectory_action import (
    JointTrajectoryActionServer,
)

import intera_interface


def start_server(node, limb, rate, mode, valid_limbs, rp):
    node.get_logger().info('Initializing node... ')

    node.get_logger().info('Initializing joint trajectory action server...')

    JointTrajectoryActionServer(node=node, limb=limb, rate=rate, mode=mode)

    try:
        rclpy.spin(node)
        rclpy.logging.get_logger().info('Joint Trajectory Action Server Running. Ctrl-c to quit')
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main():
    rclpy.init()
    node = rclpy.create_node('sawyer_joint_trajectory_action_server')

    rp = intera_interface.RobotParams(node)
    valid_limbs = rp.get_limb_names()
    if not valid_limbs:
        rp.log_message(('Cannot detect any limb parameters on this robot. Exiting.'), 'ERROR')
        return
    # Add an option for starting a server for all valid limbs
    all_limbs = valid_limbs
    all_limbs.append('all_limbs')
    arg_fmt = argparse.ArgumentDefaultsHelpFormatter
    parser = argparse.ArgumentParser(formatter_class=arg_fmt)
    parser.add_argument(
        '-l',
        '--limb',
        dest='limb',
        default=valid_limbs[0],
        choices=all_limbs,
        help='joint trajectory action server limb',
    )
    parser.add_argument('-r', '--rate', dest='rate', default=100.0, type=float, help='trajectory control rate (Hz)')
    parser.add_argument(
        '-m',
        '--mode',
        default='position_w_id',
        choices=['position_w_id', 'position', 'velocity'],
        help='control mode for trajectory execution',
    )

    args = parser.parse_args(rclpy.utilities.remove_ros_args(args=sys.argv)[1:])
    start_server(node, args.limb, args.rate, args.mode, valid_limbs, rp)


if __name__ == '__main__':
    main()
