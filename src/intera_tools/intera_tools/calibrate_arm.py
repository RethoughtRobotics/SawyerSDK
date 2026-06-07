#! /usr/bin/env python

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
import sys

import rclpy
from action_msgs.msg import GoalStatus
from intera_core_msgs.action import CalibrationCommand
from rclpy.action import ActionClient
from rclpy.node import Node

import intera_interface


class CalibrateArm(object):
    def __init__(self, node: Node, limb='right'):
        """
        @param limb: Limb to run CalibrateArm on arm side.
        """
        self._node = node
        self._limb = limb
        self._goal_handle = None

        self._client = ActionClient(self._node, CalibrationCommand, '/calibration_command')

        self._node.get_logger().info('Waiting for calibration action server...')
        server_up = self._client.wait_for_server(timeout_sec=10.0)

        if not server_up:
            self._node.get_logger().error(
                'Timed out waiting for Calibration'
                ' Server to connect. Check your ROS networking'
                '  and/or reboot the robot.'
            )
            rclpy.shutdown()
            sys.exit(1)

    def _feedback(self, feedback_msg):
        """
        Prints Calibration Command Progress
        """

        data = feedback_msg.feedback
        ratio = float(data.current_pose_number) / float(data.number_of_poses)
        print(
            '[{0}] {1}% complete - {2}'.format(
                ('#' * int(ratio * 40)).ljust(40),
                '{0:.2f}'.format(ratio * 100.0).rjust(5, ' '),
                data.current_state.ljust(10),
            ),
            end='\r',
        )

    def _send_calibration_msg(self, cmd):
        """
        Sends Calibration Command request
        """
        # Creates a goal to send to the action server.
        msg = CalibrationCommand.Goal()
        msg.command = cmd

        # Sends the goal to the action server.
        self._node.get_logger().info('Sending Calibration Request {0}.'.format(cmd.capitalize()))

        send_goal_future = self._client.send_goal_async(msg, feedback_callback=self._feedback)
        rclpy.spin_until_future_complete(self._node, send_goal_future)

        self._goal_handle = send_goal_future.result()

        if not self._goal_handle.accepted:
            self._node.get_logger().error('Calibration goal rejected by server.')
            return None

        result_futre = self._goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self._node, result_futre)

        result = result_futre.result()

        if result.status == GoalStatus.STATUS_SUCCEEDED:
            return result.result
        else:
            self._node.get_logger.error('Calibration action finished with status: {0}'.format(result.status))
            return None

    def stop_calibration(self):
        """
        Preempts calibration execution by sending cancel goal
        """
        if self._goal_handle is not None:
            self._node.get_logger().info('Cancelling calibration goal...')
            cancel_future = self._goal_handle.cancel_goal_async()
            rclpy.spin_until_future_complete(self._node, cancel_future)
            return cancel_future.resutl()

    def start_calibration(self):
        """
        Starts calibration execution by sending goal
        """
        rs = intera_interface.RobotEnable(self._node)
        # Enable robot
        rs.enable()
        limb = intera_interface.Limb(self._node, self._limb)
        # Move slowly to set neutral pose
        self._node.get_logger().info('Moving {0} arm to neutral pose...'.format(self._limb))
        limb.move_to_neutral(timeout=25.0, speed=0.1)
        # Ask robot to calibrate
        cal_result = self._send_calibration_msg(CalibrationCommand.Goal.CALIBRATION_START)
        limb.set_joint_position_speed(speed=0.3)
        return cal_result


def is_gripper_removed(node: Node):
    """
    Verify grippers are removed for calibration.
    """
    try:
        intera_interface.get_current_gripper_interface(node)
    except Exception:
        return True
    node.get_logger().error(
        'Calibration Client: Cannot calibrate with grippers attached. Remove grippers before calibration!'
    )
    return False


def main():
    rclpy.init()

    parser = argparse.ArgumentParser()
    parser.add_argument('-l', '--limb', choices=['left', 'right'], default='right', help='Calibrate the specified arm')
    args = parser.parse_args(rclpy.utilities.remove_ros_args(args=sys.argv)[1:])
    arm = args.limb

    print('Initializing node...')

    node = rclpy.create_node('sdk_calibrate_arm_{0}'.format(arm))

    node.get_logger().info('Preparing to Calibrate...')

    node.get_logger().info('IMPORTANT: Make sure to remove grippers and other attachments before running Calibrate.')

    if not is_gripper_removed(node):
        node.destroy_node()
        rclpy.shutdown()
        return 1

    ca = CalibrateArm(node, arm)

    error = None
    goal_state = None
    node.get_logger().info('Running Calibrate on {0} arm'.format(arm))
    try:
        goal_state = ca.start_calibration()
    except KeyboardInterrupt as e:
        error = e
        goal_state = ca.stop_calibration()

    if error is None and goal_state is not None and 'success' in str(goal_state).lower():
        node.get_logger().info(
            'Calibrate arm finished successfully. Please reboot your robot to use this calibration data.'
        )
    else:
        error = True
        node.get_logger().error('Calibrate arm failed with {0}'.format(goal_state))
        node.get_logger().error('Please re-run this Calibration request.')

    node.destroy_node()
    rclpy.shutdown()

    return 0 if error is None else 1


if __name__ == '__main__':
    sys.exit(main())
