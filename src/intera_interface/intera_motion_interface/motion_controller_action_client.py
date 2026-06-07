#! /usr/bin/env python

# Copyright (c) 2016-2018, Rethink Robotics Inc.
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
from action_msgs.msg import GoalStatus
from intera_motion_msgs.action import MotionCommand
from rclpy.action import ActionClient
from rclpy.node import Node


class MotionControllerActionClient(object):
    """
    Simple ROS action client for sending trajectory messages to
    the Motion Controller.
    """

    def __init__(self, node: Node):
        """
        Constructor - creates a new motion controller action client and
        waits for a connection to the motion controller action server.
        """
        self._node = node
        self._waypointSequenceId = 0

        self._send_goal_future = None
        self._goal_handle = None
        self._result_future = None

        self._client = ActionClient(self._node, MotionCommand, '/motion/motion_command')

        if not self._client.wait_for_server(timeout_sec=10.0):
            self._node.get_logger().error(
                'Timed out waiting for Motion Controller'
                ' Server to connect. Check your ROS networking'
                '  and/or reboot the robot.'
            )
            raise RuntimeError('Timed out waiting for Action Server')

    def stop_trajectory(self):
        """
        Send a Motion Stop command
        """
        goal = MotionCommand.Goal()
        goal.command = MotionCommand.Goal.MOTION_STOP
        self._send_goal(goal)

    def send_trajectory(self, trajectory):
        """
        @param trajectory: a Trajectory.msg that will be packaged up with the
            MOTION_START command and sent to the motion controller.
        @return: (void) immediately after sending
        """
        goal = MotionCommand.Goal()
        goal.command = MotionCommand.Goal.MOTION_START
        goal.trajectory = trajectory
        self._send_goal(goal)

    def _send_goal(self, goal):
        self._goal_handle = None
        self._result_future = None
        self._send_goal_future = self._client.send_goal_async(goal)
        self._send_goal_future.add_done_callback(self._goal_response_callback)

    def _goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self._node.get_logger().error('Goal rejected by Motion Controller')
        self._goal_handle = goal_handle
        self._result_future = goal_handle.get_result_async()

    def wait_for_result(self, timeout=None):
        """
        Wait for the current task to finish and then return the result
        @param timeout: maximum time to wait. If timeout is reached, return None.
        @return: the result of the MotionCommand.action
        """
        if self._send_goal_future is None:
            return None

        spin_timeout = timeout if timeout is not None else 60.0

        # Spin until goal is accepted and _result_future is populated by callback
        rclpy.spin_until_future_complete(self._node, self._send_goal_future, timeout_sec=spin_timeout)

        deadline = time.time() + (timeout if timeout is not None else 30.0)
        while self._result_future is None and time.time() < deadline:
            rclpy.spin_once(self._node, timeout_sec=0.1)

        if self._result_future is None:
            self._node.get_logger().error('Timed out waiting for result future to be set.')
            return None

        rclpy.spin_until_future_complete(self._node, self._result_future, timeout_sec=timeout)

        if not self._result_future.done():
            return None

        return self._result_future.result().result

    def get_state(self):
        """
        Get the state information of current goal.
        @return: the goal's state
        """
        if self._result_future is not None and self._result_future.done():
            return self._result_future.result().status
        if self._goal_handle is not None:
            return self._goal_handle.status
        return GoalStatus.STATUS_UNKNOWN
