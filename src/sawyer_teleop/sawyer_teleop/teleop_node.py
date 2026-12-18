"""ROS 2 teleoperation node for Sawyer supporting VR, cuff kinesthetic, and policy plan inputs."""

import argparse
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from intera_core_msgs.msg import DigitalIOState, JointCommand
from nav_msgs.msg import Path
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, Float32

from .differential_ik import BoundedLeastSquaresIK
from .kinematics import SawyerKinematics
from .setpoint import JointSetpointGenerator
from .settings import DEFAULTS, HOME_JOINTS, LIMITS, joint_names


class SawyerTeleopNode(Node):
    """Stream smooth joint commands to Sawyer's right arm from VR poses or policy paths."""

    def __init__(self, mode: str = 'vr', linear_speed: float | None = None, angular_speed: float | None = None):
        super().__init__('sawyer_teleop')
        self.mode = mode
        self.rate_hz = float(DEFAULTS['rate_hz'])
        self.dt = 1.0 / self.rate_hz
        self.linear_speed = float(DEFAULTS['linear_speed'] if linear_speed is None else linear_speed)
        self.angular_speed = float(DEFAULTS['angular_speed'] if angular_speed is None else angular_speed)
        self.kp_linear = float(DEFAULTS['kp_linear'])
        self.kp_angular = float(DEFAULTS['kp_angular'])
        self.stale_after = float(DEFAULTS['stale_after'])

        self.joint_names = joint_names('right')
        self.kin = SawyerKinematics()
        self.ik = BoundedLeastSquaresIK()
        accel_scale = float(DEFAULTS['joint_accel_scale'])
        self.generator = JointSetpointGenerator(
            LIMITS.position_low,
            LIMITS.position_high,
            LIMITS.velocity,
            np.asarray(LIMITS.acceleration) * accel_scale,
            self.dt,
        )

        self._q = None
        self._target = None  # (pos, rot, timestamp)
        self._cuff_held = False
        self._active = False

        self.cmd_pub = self.create_publisher(JointCommand, '/robot/limb/right/joint_command', 1)
        self.tcp_pub = self.create_publisher(PoseStamped, '/teleop/right/tcp', 10)

        self.create_subscription(JointState, '/robot/joint_states', self._on_joints, 10)
        self.create_subscription(DigitalIOState, '/robot/digital_io/right_lower_cuff/state', self._on_cuff, 10)
        if mode == 'vr':
            self.create_subscription(PoseStamped, DEFAULTS['vr_target_topic'], self._on_target, 10)
            self.create_subscription(Empty, DEFAULTS['vr_home_topic'], self._on_home, 10)
        elif mode == 'policy':
            self.create_subscription(Path, DEFAULTS['policy_path_topic'], self._on_path, 10)
            self.create_subscription(Float32, DEFAULTS['policy_trigger_topic'], self._on_trigger, 10)

        self.create_timer(self.dt, self._tick)
        self.get_logger().info(f'Sawyer teleop ready (mode={self.mode}, rate={self.rate_hz:.0f} Hz)')

    def _on_joints(self, msg: JointState) -> None:
        index = {name: i for i, name in enumerate(msg.name)}
        if not all(name in index for name in self.joint_names):
            return
        self._q = np.array([msg.position[index[name]] for name in self.joint_names], dtype=np.float64)
        pos, rot = self.kin.fk(self._q)
        quat = Rotation.from_matrix(rot).as_quat()
        tcp = PoseStamped()
        tcp.header.stamp = self.get_clock().now().to_msg()
        tcp.header.frame_id = 'base'
        tcp.pose.position.x, tcp.pose.position.y, tcp.pose.position.z = map(float, pos)
        tcp.pose.orientation.x, tcp.pose.orientation.y, tcp.pose.orientation.z, tcp.pose.orientation.w = map(
            float, quat
        )
        self.tcp_pub.publish(tcp)

    def _on_cuff(self, msg: DigitalIOState) -> None:
        self._cuff_held = bool(msg.state)
        if self._cuff_held:
            self._active = False

    def _on_target(self, msg: PoseStamped) -> None:
        p = msg.pose.position
        o = msg.pose.orientation
        self._target = (
            np.array([p.x, p.y, p.z], dtype=np.float64),
            Rotation.from_quat([o.x, o.y, o.z, o.w]).as_matrix(),
            time.monotonic(),
        )

    def _on_path(self, msg: Path) -> None:
        if msg.poses:
            self._on_target(msg.poses[0])

    def _on_trigger(self, msg: Float32) -> None:
        _ = msg.data

    def _on_home(self, _msg: Empty) -> None:
        if self._q is None:
            return
        cmd = JointCommand()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.mode = JointCommand.POSITION_MODE
        cmd.names = list(self.joint_names)
        cmd.position = list(HOME_JOINTS)
        self.cmd_pub.publish(cmd)
        self._active = False
        self.get_logger().info('Sent Sawyer home pose command')

    def _tick(self) -> None:
        if self._q is None or self._cuff_held or self.mode == 'hand':
            return
        if self._target is None or time.monotonic() - self._target[2] > self.stale_after:
            self._active = False
            return

        if not self._active:
            self.generator.reset(self._q)
            self._active = True

        q_ref = self.generator.state.position
        pos, rot = self.kin.fk(q_ref)
        target_pos, target_rot, _ = self._target

        v_lin = self.kp_linear * (target_pos - pos)
        lin_norm = float(np.linalg.norm(v_lin))
        if lin_norm > self.linear_speed:
            v_lin *= self.linear_speed / lin_norm

        rot_err = Rotation.from_matrix(target_rot @ rot.T).as_rotvec()
        v_ang = self.kp_angular * rot_err
        ang_norm = float(np.linalg.norm(v_ang))
        if ang_norm > self.angular_speed:
            v_ang *= self.angular_speed / ang_norm

        J = self.kin.jacobian(q_ref)
        qdot = self.ik.solve(J, np.concatenate([v_lin, v_ang]), q_ref, self.dt)
        sp = self.generator.step(qdot)

        cmd = JointCommand()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.mode = JointCommand.POSITION_MODE
        cmd.names = list(self.joint_names)
        cmd.position = sp.position.tolist()
        self.cmd_pub.publish(cmd)


def main(args=None) -> None:
    parser = argparse.ArgumentParser(description='Sawyer end-effector teleoperation node')
    parser.add_argument('--mode', choices=('vr', 'hand', 'policy'), default='vr')
    parser.add_argument('--linear-speed', type=float, default=None)
    parser.add_argument('--angular-speed', type=float, default=None)
    parsed, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args if args is None else args)
    node = SawyerTeleopNode(
        mode=parsed.mode,
        linear_speed=parsed.linear_speed,
        angular_speed=parsed.angular_speed,
    )
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
