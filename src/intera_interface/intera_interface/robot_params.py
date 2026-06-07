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

import rclpy
import rclpy.exceptions
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String


class RobotParams(object):
    """
    Interface class for essential ROS parameters on Intera robot.

    On a ROS2/bridged graph there is no global parameter server feeding
    robot_config.*, so we populate those parameters on our own node by
    reading the live robot (joint_states + urdf) once at construction.
    """

    def __init__(self, node: Node):
        self._sdk_networking_url = 'http://sdk.rethinkrobotics.com/intera/Networking'
        self._ros_networking_url = 'http://wiki.ros.org/ROS/NetworkSetup'
        self._color_dict = {'INFO': '37', 'WARN': '33', 'ERROR': '31'}
        self._color_prefix = '\033[1;{0}m'
        self._color_suffix = '\033[1;m'
        self._node = node

        if not self._node.has_parameter('robot_config.assembly_names'):
            self._node.declare_parameter('robot_config.assembly_names', [''])
        if not self._node.has_parameter('robot_config.joint_names'):
            self._node.declare_parameter('robot_config.joint_names', [''])
        if not self._node.has_parameter('robot_config.robot_class'):
            self._node.declare_parameter('robot_config.robot_class', '')
        # Add to __init__, alongside the other declare_parameter calls:
        if not self._node.has_parameter('robot_config.camera_names'):
            self._node.declare_parameter('robot_config.camera_names', [''])

        # Populate them from the running robot.
        self._populate_from_robot()
        self._populate_cameras_from_topics()

    def _populate_from_robot(self):
        joint_names = self._fetch_joint_names()
        assemblies = sorted({n.split('_')[0] for n in joint_names})
        if 'torso' not in assemblies:
            assemblies.append('torso')  # standard Sawyer assembly carries no joints
        robot_class = self._fetch_robot_class() or 'sawyer'

        try:
            self._node.set_parameters([
                Parameter('robot_config.assembly_names', Parameter.Type.STRING_ARRAY, assemblies),
                Parameter('robot_config.joint_names', Parameter.Type.STRING_ARRAY, joint_names),
                Parameter('robot_config.robot_class', Parameter.Type.STRING, robot_class),
            ])

        except Exception as e:
            self._node.get_logger().error('RobotParams: failed to set robot_config params: {0}'.format(e))

        if not joint_names:
            self._node.get_logger().error(
                'RobotParams: no joint names received from robot; robot_config.* will be empty.'
            )

    def _fetch_joint_names(self, topic='/robot/joint_states', timeout_sec=5.0):
        got = {}

        def _cb(msg):
            if msg.name:
                got['names'] = list(msg.name)

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
        sub = self._node.create_subscription(JointState, topic, _cb, qos)
        try:
            end = self._node.get_clock().now().nanoseconds + int(timeout_sec * 1e9)
            while 'names' not in got and self._node.get_clock().now().nanoseconds < end:
                rclpy.spin_once(self._node, timeout_sec=0.1)
        finally:
            self._node.destroy_subscription(sub)
        return got.get('names', [])

    def _fetch_robot_class(self, topic='/robot/urdf', timeout_sec=3.0):
        got = {}

        def _cb(msg):
            got['urdf'] = msg.data

        # urdf is latched -> need transient_local durability to receive it
        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
        )
        sub = self._node.create_subscription(String, topic, _cb, qos)
        try:
            end = self._node.get_clock().now().nanoseconds + int(timeout_sec * 1e9)
            while 'urdf' not in got and self._node.get_clock().now().nanoseconds < end:
                rclpy.spin_once(self._node, timeout_sec=0.1)
        finally:
            self._node.destroy_subscription(sub)

        urdf = got.get('urdf', '')
        import re

        m = re.search(r'<robot[^>]*\bname="([^"]+)"', urdf)
        return m.group(1) if m else None

    def _populate_cameras_from_topics(self, timeout_sec=3.0):
        """
        Discover available cameras by scanning live topics under
        /io/internal_camera/. Looks for any topic ending in /image_raw,
        which exists for every camera regardless of rectification support.
        """
        import re

        camera_names = []
        end = self._node.get_clock().now().nanoseconds + int(timeout_sec * 1e9)

        while not camera_names and self._node.get_clock().now().nanoseconds < end:
            topic_list = self._node.get_topic_names_and_types()
            for topic_name, _ in topic_list:
                # Match /io/internal_camera/<camera_name>/image_raw
                m = re.match(r'^/io/internal_camera/(\w+)/image_raw$', topic_name)
                if m:
                    camera_names.append(m.group(1))
            if not camera_names:
                rclpy.spin_once(self._node, timeout_sec=0.1)

        try:
            self._node.set_parameters([
                Parameter('robot_config.camera_names', Parameter.Type.STRING_ARRAY, camera_names)
            ])
        except Exception as e:
            self._node.get_logger().error('RobotParams: failed to set camera_names param: {0}'.format(e))

        if not camera_names:
            self._node.get_logger().warn('RobotParams: no cameras discovered under /io/internal_camera/')
        else:
            self._node.get_logger().info('RobotParams: discovered cameras: {0}'.format(camera_names))

    # ------------------------------------------------------------------ #
    # getters — now just READ the params (no declare here anymore)
    # ------------------------------------------------------------------ #

    def get_camera_names(self):
        return self._node.get_parameter('robot_config.camera_names').value or []

    def get_camera_details(self):
        """
        Returns a dict of camera_name -> detail dict, matching the structure
        expected by intera_interface.Cameras.__init__:
            camera_param_dict[camera]['cameraType']

        Camera types (from camera.py capabilities map):
            'ienso_ethernet' — color, auto_exposure, auto_gain  → head_camera
            'cognex'         — mono                             → right_hand_camera
        """
        names = self.get_camera_names()
        details = {}
        for name in names:
            if name == 'head_camera':
                details[name] = {
                    'cameraType': 'ienso_ethernet',  # color, supports auto exposure/gain
                }
            elif name == 'right_hand_camera':
                details[name] = {
                    'cameraType': 'cognex',  # mono only
                }
            else:
                # Unknown camera — default to basic mono type
                details[name] = {
                    'cameraType': 'cognex',
                }
        return details

    def get_limb_names(self):
        non_limb_assemblies = ['torso', 'head']
        return list(set(self.get_robot_assemblies()).difference(non_limb_assemblies))

    def get_robot_assemblies(self):
        return self._node.get_parameter('robot_config.assembly_names').value or []

    def get_joint_names(self, limb_name):
        all_names = self._node.get_parameter('robot_config.joint_names').value or []
        # the flat param holds every joint; filter to the requested limb
        return [n for n in all_names if n.startswith(limb_name + '_')]

    def get_robot_name(self):
        return self._node.get_parameter('robot_config.robot_class').value or None

    def _log_networking_error(self):
        msg = (
            'Failed to connect to the ROS parameter server!\n'
            'Please check to make sure your ROS networking is '
            'properly configured:\n'
            'Intera SDK Networking Reference: {0}\n'
            'ROS Networking Reference:        {1}'
        ).format(self._sdk_networking_url, self._ros_networking_url)
        self.log_message(msg, 'ERROR')

    def log_message(self, msg, level='INFO'):
        print(
            ('{0}[{1}] {2}{3}').format(
                self._color_prefix.format(self._color_dict[level]), level, msg, self._color_suffix
            )
        )
