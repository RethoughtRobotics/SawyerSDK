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
Intera RSDK Joint Trajectory Action Server
"""

from __future__ import absolute_import

import bisect
import math
import operator
import time as _wtime
from copy import deepcopy

import intera_control
import intera_dataflow
import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rcl_interfaces.msg import SetParametersResult
from rclpy.action import ActionServer
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from std_msgs.msg import (
    UInt16,
)
from trajectory_msgs.msg import (
    JointTrajectoryPoint,
)

import intera_interface

from . import bezier, minjerk


class JointTrajectoryActionServer(object):
    def __init__(self, node: Node, limb, rate=100.0, mode='position_w_id', interpolation='minjerk'):
        self._dyn = self._load_params(node)
        self._node = node

        def _on_set_parameters(params):
            for param in params:
                if param.name in self._dyn:
                    self._dyn[param.name] = param.value
            return SetParametersResult(successful=True)

        node.add_on_set_parameters_callback(_on_set_parameters)
        self._ns = 'robot/limb/' + limb
        self._fjt_ns = self._ns + '/follow_joint_trajectory'

        self._server = ActionServer(
            self._node,
            FollowJointTrajectory,
            self._fjt_ns,
            execute_callback=self._on_trajectory_action,
            callback_group=ReentrantCallbackGroup(),
        )

        self._action_name = self._node.get_name()
        self._limb = intera_interface.Limb(node=self._node, limb=limb, synchronous_pub=True)
        self._enable = intera_interface.RobotEnable(node=self._node)
        self._name = limb
        self._interpolation = interpolation
        self._cuff = intera_interface.Cuff(node=self._node, limb=limb)
        # Verify joint control mode
        self._mode = mode
        if self._mode != 'position' and self._mode != 'position_w_id' and self._mode != 'velocity':
            self._node.get_logger().error(
                f"{self._action_name}: Action Server Creation Failed - Provided Invalid Joint Control Mode '{self.mode}' (Options: 'position_w_id', 'position', 'velocity')"
            )
            return

        self._alive = True
        # Action Feedback/Result
        self._fdbk = FollowJointTrajectory.Feedback()
        self._result = FollowJointTrajectory.Result()

        # Controller parameters from arguments, messages, and dynamic
        # reconfigure
        self._control_rate = rate  # Hz
        self._control_joints = []
        self._pid_gains = {'kp': dict(), 'ki': dict(), 'kd': dict()}
        self._goal_time = 0.0
        self._stopped_velocity = 0.0
        self._goal_error = dict()
        self._path_thresh = dict()

        # Create our PID controllers
        self._pid = dict()
        for joint in self._limb.joint_names():
            self._pid[joint] = intera_control.PID()

        # Create our spline coefficients
        self._coeff = [None] * len(self._limb.joint_names())

        # Set joint state publishing to specified control rate
        self._pub_rate = self._node.create_publisher(UInt16, '/robot/joint_state/publish_rate', 10)
        msg = UInt16()
        msg.data = int(self._control_rate)
        self._pub_rate.publish(msg)

    def _load_params(self, node):
        def _param(name, default):
            if node.has_parameter(name):
                return node.get_parameter(name).value
            return node.declare_parameter(name, default).value

        params = {}
        params['goal_time'] = _param('goal_time', 1.5)
        params['stopped_velocity_tolerance'] = _param('stopped_velocity_tolerance', 0.5)
        joints = (
            'right_j0',
            'right_j1',
            'right_j2',
            'right_j3',
            'right_j4',
            'right_j5',
            'right_j6',
        )

        for jnt in joints:
            params[jnt + '_trajectory'] = _param(jnt + '_trajectory', -1.0)
            params[jnt + '_goal'] = _param(jnt + '_goal', -1.0)
            params[jnt + '_kp'] = _param(jnt + '_kp', 2.0)
            params[jnt + '_ki'] = _param(jnt + '_ki', 0.0)
            params[jnt + '_kd'] = _param(jnt + '_kd', 0.0)

        return params

    def robot_is_enabled(self):
        return self._enable.state().enabled

    def clean_shutdown(self):
        self._alive = False
        self._limb.exit_control_mode()

    def _get_trajectory_parameters(self, joint_names, goal, goal_handle):
        # For each input trajectory, if path, goal, or goal_time tolerances
        # provided, we will use these as opposed to reading from the
        # parameter server/dynamic reconfigure

        # Goal time tolerance - time buffer allowing goal constraints to be met
        if goal.goal_time_tolerance:
            self._goal_time = goal.goal_time_tolerance.sec + goal.goal_time_tolerance.nanosec * 1e-9
        else:
            self._goal_time = self._dyn['goal_time']
        # Stopped velocity tolerance - max velocity at end of execution
        self._stopped_velocity = self._dyn['stopped_velocity_tolerance']

        # Path execution and goal tolerances per joint
        for jnt in joint_names:
            if jnt not in self._limb.joint_names():
                self._node.get_logger().error(
                    f'{self._action_name}: Trajectory Aborted - Provided Invalid Joint Name {jnt}'
                )
                self._result.error_code = self._result.INVALID_JOINTS
                goal_handle.abort()
                return
            # Path execution tolerance
            path_error = self._dyn[jnt + '_trajectory']
            if goal.path_tolerance:
                for tolerance in goal.path_tolerance:
                    if jnt == tolerance.name:
                        if tolerance.position != 0.0:
                            self._path_thresh[jnt] = tolerance.position
                        else:
                            self._path_thresh[jnt] = path_error
            else:
                self._path_thresh[jnt] = path_error
            # Goal error tolerance
            goal_error = self._dyn[jnt + '_goal']
            if goal.goal_tolerance:
                for tolerance in goal.goal_tolerance:
                    if jnt == tolerance.name:
                        if tolerance.position != 0.0:
                            self._goal_error[jnt] = tolerance.position
                        else:
                            self._goal_error[jnt] = goal_error
            else:
                self._goal_error[jnt] = goal_error

            # PID gains if executing using the velocity (integral) controller
            if self._mode == 'velocity':
                self._pid[jnt].set_kp(self._dyn[jnt + '_kp'])
                self._pid[jnt].set_ki(self._dyn[jnt + '_ki'])
                self._pid[jnt].set_kd(self._dyn[jnt + '_kd'])
                self._pid[jnt].initialize()

    def _get_current_position(self, joint_names):
        return [self._limb.joint_angle(joint) for joint in joint_names]

    def _get_current_velocities(self, joint_names):
        return [self._limb.joint_velocity(joint) for joint in joint_names]

    def _get_current_error(self, joint_names, set_point):
        current = self._get_current_position(joint_names)
        error = list(map(operator.sub, set_point, current))
        return zip(joint_names, error)

    def _update_feedback(self, cmd_point, jnt_names, cur_time, goal_handle):
        self._fdbk.header.stamp = self._node.get_clock().now().to_msg()
        self._fdbk.joint_names = jnt_names
        self._fdbk.desired = cmd_point
        self._fdbk.desired.time_from_start = Duration(sec=int(cur_time), nanosec=int(cur_time % 1 * 1e-9))
        self._fdbk.actual.positions = self._get_current_position(jnt_names)
        self._fdbk.actual.time_from_start = Duration(sec=int(cur_time), nanosec=int(cur_time % 1 * 1e-9))
        self._fdbk.error.positions = list(map(operator.sub, self._fdbk.desired.positions, self._fdbk.actual.positions))
        self._fdbk.error.time_from_start = Duration(sec=int(cur_time), nanosec=int(cur_time % 1 * 1e-9))
        goal_handle.publish_feedback(self._fdbk)

    def _command_stop(self, joint_names, joint_angles, start_time, dimensions_dict):
        if self._cuff.cuff_button() or self._limb.has_collided() or not self.robot_is_enabled() or not self._alive:
            self._limb.exit_control_mode()
        elif self._mode == 'velocity':
            velocities = [0.0] * len(joint_names)
            cmd = dict(zip(joint_names, velocities))
            self._limb.set_joint_velocities(cmd)
        elif self._mode == 'position' or self._mode == 'position_w_id':
            pnt = JointTrajectoryPoint()
            pnt.positions = list(joint_angles.values()) if joint_angles else self._get_current_position(joint_names)
            # pnt.positions = self._get_current_position(joint_names)
            if self._mode == 'position' and self._alive:
                self._limb.set_joint_positions(dict(zip(joint_names, pnt.positions)))
            if self._mode == 'position_w_id' and self._alive:
                # zero inverse dynamics feedforward command
                pnt.velocities = [0.0] * len(joint_names)
                pnt.accelerations = [0.0] * len(joint_names)
                self._limb.set_joint_trajectory(joint_names, pnt.positions, pnt.velocities, pnt.accelerations)

    def _command_joints(self, joint_names, point, start_time, dimensions_dict, goal_handle):
        if self._limb.has_collided() or not self.robot_is_enabled() or not self._alive or self._cuff.cuff_button():
            self._node.get_logger().error(
                '{0}: Robot arm in Error state. Stopping execution.'.format(self._action_name)
            )
            self._limb.exit_control_mode()
            self._result.error_code = self._result.PATH_TOLERANCE_VIOLATED
            self._server.set_aborted(self._result)
            return False
        elif goal_handle.is_cancel_requested or not self.robot_is_enabled():
            self._node.get_logger().warn(
                '{0}: Trajectory execution Preempted. Stopping execution.'.format(self._action_name)
            )
            self._limb.exit_control_mode()
            goal_handle.canceled()
            self._command_stop(joint_names)
            return False
        velocities = []
        deltas = self._get_current_error(joint_names, point.positions)
        for delta in deltas:
            if math.fabs(delta[1]) >= self._path_thresh[delta[0]] and self._path_thresh[delta[0]] >= 0.0:
                self._node.get_logger().error(
                    f'{self._action_name}: Exceeded Error Threshold on {delta[0]}: {str(delta[1])}'
                )
                self._result.error_code = self._result.PATH_TOLERANCE_VIOLATED
                goal_handle.abort()
                self._limb.exit_control_mode()
                self._command_stop(joint_names)
                return False
            if self._mode == 'velocity':
                velocities.append(self._pid[delta[0]].compute_output(delta[1]))
        if self._mode == 'velocity':
            self._limb.set_joint_velocities(dict(zip(joint_names, velocities)))
        if self._mode == 'position':
            self._limb.set_joint_positions(dict(zip(joint_names, point.positions)))
        if self._mode == 'position_w_id':
            self._limb.set_joint_trajectory(joint_names, point.positions, point.velocities, point.accelerations)
        return True

    def _get_bezier_point(self, b_matrix, idx, t, cmd_time, dimensions_dict):
        pnt = JointTrajectoryPoint()
        pnt.time_from_start = Duration(sec=int(cmd_time), nanosec=int(cmd_time % 1) * 1e-9)
        num_joints = b_matrix.shape[0]
        pnt.positions = [0.0] * num_joints
        if dimensions_dict['velocities']:
            pnt.velocities = [0.0] * num_joints
        if dimensions_dict['accelerations']:
            pnt.accelerations = [0.0] * num_joints
        for jnt in range(num_joints):
            b_point = bezier.bezier_point(b_matrix[jnt, :, :, :], idx, t)
            # Positions at specified time
            pnt.positions[jnt] = b_point[0]
            # Velocities at specified time
            if dimensions_dict['velocities']:
                pnt.velocities[jnt] = b_point[1]
            # Accelerations at specified time
            if dimensions_dict['accelerations']:
                pnt.accelerations[jnt] = b_point[-1]
        return pnt

    def _compute_bezier_coeff(self, joint_names, trajectory_points, dimensions_dict):
        # Compute Full Bezier Curve
        num_joints = len(joint_names)
        num_traj_pts = len(trajectory_points)
        num_traj_dim = sum(dimensions_dict.values())
        num_b_values = len(['b0', 'b1', 'b2', 'b3'])
        b_matrix = np.zeros(shape=(num_joints, num_traj_dim, num_traj_pts - 1, num_b_values))
        for jnt in range(num_joints):
            traj_array = np.zeros(shape=(len(trajectory_points), num_traj_dim))
            for idx, point in enumerate(trajectory_points):
                current_point = list()
                current_point.append(point.positions[jnt])
                if dimensions_dict['velocities']:
                    current_point.append(point.velocities[jnt])
                if dimensions_dict['accelerations']:
                    current_point.append(point.accelerations[jnt])
                traj_array[idx, :] = current_point
            d_pts = bezier.de_boor_control_pts(traj_array)
            b_matrix[jnt, :, :, :] = bezier.bezier_coefficients(traj_array, d_pts)
        return b_matrix

    def _get_minjerk_point(self, m_matrix, idx, t, cmd_time, dimensions_dict):
        pnt = JointTrajectoryPoint()
        pnt.time_from_start = Duration(sec=int(cmd_time), nanosec=int(cmd_time % 1) * 1e-9)
        num_joints = m_matrix.shape[0]
        pnt.positions = [0.0] * num_joints
        if dimensions_dict['velocities']:
            pnt.velocities = [0.0] * num_joints
        if dimensions_dict['accelerations']:
            pnt.accelerations = [0.0] * num_joints
        for jnt in range(num_joints):
            m_point = minjerk.minjerk_point(m_matrix[jnt, :, :, :], idx, t)
            # Positions at specified time
            pnt.positions[jnt] = m_point[0]
            # Velocities at specified time
            if dimensions_dict['velocities']:
                pnt.velocities[jnt] = m_point[1]
            # Accelerations at specified time
            if dimensions_dict['accelerations']:
                pnt.accelerations[jnt] = m_point[-1]
        return pnt

    def _compute_minjerk_coeff(self, joint_names, trajectory_points, point_duration, dimensions_dict):
        # Compute Full Minimum Jerk Curve
        num_joints = len(joint_names)
        num_traj_pts = len(trajectory_points)
        num_traj_dim = sum(dimensions_dict.values())
        num_m_values = len(['a0', 'a1', 'a2', 'a3', 'a4', 'a5', 'tm'])
        m_matrix = np.zeros(shape=(num_joints, num_traj_dim, num_traj_pts - 1, num_m_values))
        for jnt in range(num_joints):
            traj_array = np.zeros(shape=(len(trajectory_points), num_traj_dim))
            for idx, point in enumerate(trajectory_points):
                current_point = list()
                current_point.append(point.positions[jnt])
                if dimensions_dict['velocities']:
                    current_point.append(point.velocities[jnt])
                if dimensions_dict['accelerations']:
                    current_point.append(point.accelerations[jnt])
                traj_array[idx, :] = current_point
            m_matrix[jnt, :, :, :] = minjerk.minjerk_coefficients(traj_array, point_duration)
        return m_matrix

    def _determine_dimensions(self, trajectory_points):
        # Determine dimensions supplied
        position_flag = True
        velocity_flag = len(trajectory_points[0].velocities) != 0 and len(trajectory_points[-1].velocities) != 0
        acceleration_flag = (
            len(trajectory_points[0].accelerations) != 0 and len(trajectory_points[-1].accelerations) != 0
        )
        return {'positions': position_flag, 'velocities': velocity_flag, 'accelerations': acceleration_flag}

    def _on_trajectory_action(self, goal_handle):
        goal = goal_handle.request
        joint_names = goal.trajectory.joint_names
        trajectory_points = goal.trajectory.points
        # Load parameters for trajectory
        self._get_trajectory_parameters(joint_names, goal, goal_handle)
        # Create a new discretized joint trajectory
        num_points = len(trajectory_points)
        if num_points == 0:
            self._node.get_logger().error(f'{self._action_name}: Empty Trajectory')
            goal_handle.abort()
            return
        self._node.get_logger().info(f'{self._action_name}: Executing requested joint trajectory')
        self._node.get_logger().debug('Trajectory Points: {0}'.format(trajectory_points))
        for jnt_name, jnt_value in self._get_current_error(joint_names, trajectory_points[0].positions):
            if abs(self._path_thresh[jnt_name]) < abs(jnt_value):
                self._node.get_logger().error(
                    (
                        '{0}: Initial Trajectory point violates '
                        'threshold on joint {1} with delta {2} radians. '
                        'Aborting trajectory execution.'
                    ).format(self._action_name, jnt_name, jnt_value)
                )
                goal_handle.abort()
                return

        dimensions_dict = self._determine_dimensions(trajectory_points)

        # Force Velocites/Accelerations to zero at the final timestep
        # if they exist in the trajectory
        # Remove this behavior if you are stringing together trajectories,
        # and want continuous, non-zero velocities/accelerations between
        # trajectories
        if dimensions_dict['velocities']:
            trajectory_points[-1].velocities = [0.0] * len(joint_names)
        if dimensions_dict['accelerations']:
            trajectory_points[-1].accelerations = [0.0] * len(joint_names)

        # Compute Full Bezier Curve Coefficients for all 7 joints
        pnt_times = [pnt.time_from_start.sec + pnt.time_from_start.nanosec * 1e-9 for pnt in trajectory_points]

        try:
            if self._interpolation == 'minjerk':
                # Compute Full MinJerk Curve Coefficients for all 7 joints
                point_duration = [pnt_times[i + 1] - pnt_times[i] for i in range(len(pnt_times) - 1)]
                m_matrix = self._compute_minjerk_coeff(joint_names, trajectory_points, point_duration, dimensions_dict)
            else:
                # Compute Full Bezier Curve Coefficients for all 7 joints
                b_matrix = self._compute_bezier_coeff(joint_names, trajectory_points, dimensions_dict)
        except Exception as ex:
            self._node.get_logger().error(
                ('{0}: Failed to compute a Bezier trajectory for {1} arm with error "{2}: {3}"').format(
                    self._action_name, self._name, type(ex).__name__, ex
                )
            )
            goal_handle.abort()
            return self._result

        # Wait for the specified execution time, if not provided use now
        hdr = goal.trajectory.header.stamp
        start_time = hdr.sec + hdr.nanosec * 1e-9
        if start_time == 0.0:
            start_time = self._node.get_clock().now().nanoseconds * 1e-9
        intera_dataflow.wait_for(
            self._node, lambda: self._node.get_clock().now().nanoseconds * 1e-9 >= start_time, timeout=float(3600)
        )

        while self._node.get_clock().now().nanoseconds * 1e-9 < start_time and rclpy.ok() and self.robot_is_enabled():
            _wtime.sleep(0.001)

        _period = 1.0 / self._control_rate

        # Loop until end of trajectory time.  Provide a single time step
        # of the control rate past the end to ensure we get to the end.
        # Keep track of current indices for spline segment generation
        now_from_start = self._node.get_clock().now().nanoseconds * 1e-9 - start_time

        while now_from_start < pnt_times[-1] and rclpy.ok() and self.robot_is_enabled():
            _iter_start = _wtime.time()
            idx = bisect.bisect_left(pnt_times, now_from_start) - 1
            idx = max(0, min(idx, len(pnt_times) - 2))
            t_seg_start = pnt_times[idx]
            t_seg_end = pnt_times[idx + 1]
            seg_dur = t_seg_end - t_seg_start
            t = (now_from_start - t_seg_start) / seg_dur if seg_dur > 0.0 else 0.0
            t = max(0.0, min(1.0, t))

            if self._interpolation == 'minjerk':
                point = self._get_minjerk_point(m_matrix, idx, t, now_from_start, dimensions_dict)
            else:
                point = self._get_bezier_point(b_matrix, idx, t, now_from_start, dimensions_dict)
            # Command Joint Position, Velocity, Acceleration
            command_executed = self._command_joints(
                joint_names, point, start_time, dimensions_dict, goal_handle=goal_handle
            )
            self._update_feedback(point, joint_names, now_from_start, goal_handle=goal_handle)
            if not command_executed:
                return self._result

            _remaining = _period - (_wtime.time() - _iter_start)
            if _remaining > 0.0:
                _wtime.sleep(_remaining)

            now_from_start = self._node.get_clock().now().nanoseconds * 1e-9 - start_time

        # Keep trying to meet goal until goal_time constraint expired
        last = trajectory_points[-1]
        last_time = pnt_times[-1]
        end_angles = dict(zip(joint_names, last.positions))

        def check_goal_state():
            for error in self._get_current_error(joint_names, last.positions):
                if self._goal_error[error[0]] > 0 and self._goal_error[error[0]] < math.fabs(error[1]):
                    return error[0]
            if (
                self._stopped_velocity > 0.0
                and max([abs(cur_vel) for cur_vel in self._get_current_velocities(joint_names)])
                > self._stopped_velocity
            ):
                return False
            else:
                return True

        now_from_start = self._node.get_clock().now().nanoseconds * 1e-9 - start_time
        while now_from_start < (last_time + self._goal_time) and rclpy.ok() and self.robot_is_enabled():
            _iter_start = _wtime.time()
            if not self._command_joints(joint_names, last, start_time, dimensions_dict, goal_handle=goal_handle):
                return self._result
            now_from_start = self._node.get_clock().now().nanoseconds * 1e-9 - start_time
            self._update_feedback(deepcopy(last), joint_names, now_from_start, goal_handle=goal_handle)
            _remaining = _period - (_wtime.time() - _iter_start)
            if _remaining > 0.0:
                _wtime.sleep(_remaining)

        now_from_start = self._node.get_clock().now().nanoseconds * 1e-9 - start_time
        self._update_feedback(deepcopy(last), joint_names, now_from_start, goal_handle=goal_handle)

        # Verify goal constraint
        result = check_goal_state()
        if result is True:
            self._node.get_logger().info(f'{self._action_name}: Joint Trajectory Action Succeeded for {self._name} arm')
            self._result.error_code = self._result.SUCCESSFUL
            goal_handle.succeed()
        elif result is False:
            self._node.get_logger().error(
                f'{self._action_name}: Exceeded Max Goal Velocity Threshold for {self._name} arm'
            )
            self._result.error_code = self._result.GOAL_TOLERANCE_VIOLATED
            goal_handle.abort()
        else:
            self._node.get_logger().error(f'{self._action_name}: Exceeded Goal Threshold Error {self._name} for %s arm')
            self._result.error_code = self._result.GOAL_TOLERANCE_VIOLATED
            goal_handle.abort()
        self._command_stop(goal.trajectory.joint_names, end_angles, start_time, dimensions_dict)
        return self._result
