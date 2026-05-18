from __future__ import absolute_import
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

import errno
import re
import sys

from threading import Lock

import rclpy
from rclpy.node import Node

from std_msgs.msg import Bool as Bool
from std_msgs.msg import Empty as Empty

import intera_dataflow
from intera_core_msgs.msg import RobotAssemblyState

from . import settings


class RobotEnable(object):
    """
    Class RobotEnable - simple control/status wrapper around robot state

    enable()  - enable all joints
    disable() - disable all joints
    reset()   - reset all joints, reset all jrcp faults, disable the robot
    stop()    - stop the robot, similar to hitting the e-stop button
    """

    param_lock = Lock()

    def __init__(self, node: Node, versioned=False):
        """
        Version checking capable constructor.

        @type versioned: bool
        @param versioned: True to check robot software version
        compatibility on initialization. False (default) to ignore.

        The compatibility of robot versions to SDK (intera_interface)
        versions is defined in the L{intera_interface.VERSIONS_SDK2ROBOT}.

        By default, the class does not check, but all examples do. The
        example behavior can be overridden by changing the value of
        L{intera_interface.CHECK_VERSION} to False.
        """
        self._state = None
        state_topic = 'robot/state'
        self._node = node
        self._state_sub = self._node.create_subscription(RobotAssemblyState, state_topic, self._state_callback, 10)

        if versioned and not self.version_check():
            sys.exit(1)

        intera_dataflow.wait_for(
            self._node,
            lambda: self._state is not None,
            timeout=5.0,
            timeout_msg=(f'Failed to get robot state on {state_topic}'),
        )

    def _state_callback(self, msg):
        self._state = msg

    def _toggle_enabled(self, status):

        pub = self._node.create_publisher(Bool, 'robot/set_super_enable', 10)
        
        intera_dataflow.wait_for(
            self._node,
            test=lambda: self._state.enabled == status,
            timeout=2.0 if status else 5.0,
            timeout_msg=f"Failed to {'en' if status else 'dis'}able robot",
            body=lambda: pub.publish(Bool(data=status)),
        )

        self._node.get_logger().info(f"Robot {'Enabled' if status else 'Disabled'}")

    def state(self):
        """
        Returns the last known robot state.

        @rtype: intera_core_msgs/RobotAssemblyState
        @return: Returns the last received RobotAssemblyState message
        """
        return self._state

    def enable(self):
        """
        Enable all joints
        """
        if self._state.stopped:
            self._node.get_logger().info('Robot Stopped: Attempting Reset...')
            self.reset(self._node)
        self._toggle_enabled(True)

    def disable(self):
        """
        Disable all joints
        """
        self._toggle_enabled(False)

    def reset(self):
        """
        Reset all joints.  Trigger JRCP hardware to reset all faults.  Disable
        the robot.
        """
        error_not_stopped = """\
Robot is not in a Error State. Cannot perform Reset.
"""
        error_estop = """\
E-Stop is ASSERTED. Disengage E-Stop and then reset the robot.
"""
        error_nonfatal = """Non-fatal Robot Error on reset.
Robot reset cleared stopped state and robot can be enabled, but a non-fatal
error persists. Check diagnostics or rethink.log for more info.
"""
        error_env = """Failed to reset robot.
Please verify that the ROS_IP or ROS_HOSTNAME environment variables are set
and resolvable. For more information please visit:
http://sdk.rethinkrobotics.com/intera/SDK_Shell
"""

        def is_reset():
            return (
                not self._state.enabled
                and not self._state.stopped
                and not self._state.error
                and self._state.estop_button == 0
                and self._state.estop_source == 0
            )
        
        pub = self._node.create_publisher(Empty, 'robot/set_super_reset', 10)

        if self._state.stopped and self._state.estop_button == RobotAssemblyState.ESTOP_BUTTON_PRESSED:
            self._node.get_logger().error(error_estop)
            raise IOError(errno.EREMOTEIO, 'Failed to Reset: E-Stop Engaged')

        if not self._state.stopped:
            self._node.get_logger().error(error_not_stopped)
            raise IOError(errno.EREMOTEIO, 'Failed to Reset due to lack of Error State.')

        self._node.get_logger().info('Resetting robot...')
        try:
            intera_dataflow.wait_for(
                node=self._node,
                test=is_reset,
                timeout=5.0,
                timeout_msg=error_env,
                body=lambda: pub.publish(Empty()),
            )
        except OSError as e:
            if e.errno == errno.ETIMEDOUT:
                
                if self._state.error and not self._state.stopped:
                    self._node.get_logger().warning(error_nonfatal)
                    return False
            raise

    def stop(self):
        """
        Simulate an e-stop button being pressed.  Robot must be reset to clear
        the stopped state.
        """
        pub = self._node.create_publisher(Empty, 'robot/set_super_stop', 10)

        intera_dataflow.wait_for(
            self._node,
            test=lambda: self._state.stopped,
            timeout=5.0,
            timeout_msg="Failed to stop the robot",
            body=lambda: pub.publish(Empty()),
        )

    def version_check(self):
        """
        Verifies the version of the software running on the robot is
        compatible with this local version of the Intera SDK.

        Currently uses the variables in intera_interface.settings and
        can be overridden for all default examples by setting CHECK_VERSION
        to False.

        @rtype: bool
        @return: Returns True if SDK version is compatible with robot Version, False otherwise
        """
        param_name = "manifest.robot_software.version.HLR_VERSION_STRING"
        sdk_version = settings.SDK_VERSION

        # get local lock for rosparam threading bug
        with self.__class__.param_lock:
            robot_version = self._node.declare_parameter(param_name, None).value

        if not robot_version:
            self._node.get_logger().warning("RobotEnable: Failed to retrieve robot version "
                                         f"from rosparam: {param_name}\n"
                                         "Verify robot state and connectivity "
                                         "(i.e. ROS_MASTER_URI)")
            return False

        else:
            
            # parse out first 3 digits of robot version tag
            pattern = ("^([0-9]+)\.([0-9]+)\.([0-9]+)")
            match = re.search(pattern, robot_version)

            if not match:

                self._node.get_logger().warning(f"RobotEnable: Invalid version: {robot_version}")

                return False
            
            robot_version = match.group(0)

            if robot_version not in settings.VERSIONS_SDK2ROBOT[sdk_version]:
                
                errstr_version = f"""RobotEnable: Software Version Mismatch.
Robot Software version ({robot_version}) does not match local SDK version ({sdk_version}).

Please update your Robot Software.
See:
http://sdk.rethinkrobotics.com/intera/Software_Update
"""
                self._node.get_logger().error(errstr_version)
                return False
            
        return True
