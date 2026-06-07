import argparse
import sys

import PyKDL
import rclpy
from geometry_msgs.msg import PoseStamped
from intera_motion_interface import MotionTrajectory, MotionWaypoint, MotionWaypointOptions
from intera_motion_msgs.msg import TrajectoryOptions

from intera_interface import Limb


def pose_to_kdl(pose):
    """Convert a geometry_msgs Pose to a PyKDL Frame."""
    return PyKDL.Frame(
        PyKDL.Rotation.Quaternion(pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w),
        PyKDL.Vector(pose.position.x, pose.position.y, pose.position.z),
    )


def kdl_to_pose(frame):
    """Convert a PyKDL Frame back to a geometry_msgs Pose."""
    from geometry_msgs.msg import Pose

    pose = Pose()
    pose.position.x = frame.p.x()
    pose.position.y = frame.p.y()
    pose.position.z = frame.p.z()
    q = frame.M.GetQuaternion()
    pose.orientation.x = q[0]
    pose.orientation.y = q[1]
    pose.orientation.z = q[2]
    pose.orientation.w = q[3]
    return pose


def main():
    """
    Move the robot arm to the specified configuration.
    Call using:
    $ rosrun intera_examples go_to_cartesian_pose.py  [arguments: see below]
    -p 0.4 -0.3 0.18 -o 0.0 1.0 0.0 0.0 -t right_hand
    --> Go to position: x=0.4, y=-0.3, z=0.18 meters
    --> with quaternion orientation (0, 1, 0, 0) and tip name right_hand
    --> The current position or orientation will be used if only one is provided.
    -q 0.0 -0.9 0.0 1.8 0.0 -0.9 0.0
    --> Go to joint angles: 0.0 -0.9 0.0 1.8 0.0 -0.9 0.0 using default settings
    --> If a Cartesian pose is not provided, Forward kinematics will be used
    --> If a Cartesian pose is provided, the joint angles will be used to bias the nullspace
    -R 0.01 0.02 0.03 0.1 0.2 0.3 -T
    -> Jog arm with Relative Pose (in tip frame)
    -> x=0.01, y=0.02, z=0.03 meters, roll=0.1, pitch=0.2, yaw=0.3 radians
    -> The fixed position and orientation paramters will be ignored if provided
    """
    arg_fmt = argparse.RawDescriptionHelpFormatter
    parser = argparse.ArgumentParser(formatter_class=arg_fmt, description=main.__doc__)
    parser.add_argument('-p', '--position', type=float, nargs='+', help='Desired end position: X, Y, Z')
    parser.add_argument('-o', '--orientation', type=float, nargs='+', help='Orientation as a quaternion (x, y, z, w)')
    parser.add_argument(
        '-R',
        '--relative_pose',
        type=float,
        nargs='+',
        help='Jog pose by a relative amount in the base frame: X, Y, Z, roll, pitch, yaw',
    )
    parser.add_argument(
        '-T', '--in_tip_frame', action='store_true', help='For relative jogs, job in tip frame (default is base frame)'
    )
    parser.add_argument(
        '-q',
        '--joint_angles',
        type=float,
        nargs='+',
        default=[],
        help='A list of joint angles, one for each of the 7 joints, J0...J6',
    )
    parser.add_argument('-t', '--tip_name', default='right_hand', help='The tip name used by the Cartesian pose')
    parser.add_argument('--linear_speed', type=float, default=0.6, help='The max linear speed of the endpoint (m/s)')
    parser.add_argument(
        '--linear_accel', type=float, default=0.6, help='The max linear acceleration of the endpoint (m/s/s)'
    )
    parser.add_argument(
        '--rotational_speed', type=float, default=1.57, help='The max rotational speed of the endpoint (rad/s)'
    )
    parser.add_argument(
        '--rotational_accel', type=float, default=1.57, help='The max rotational acceleration of the endpoint (rad/s/s)'
    )
    parser.add_argument(
        '--timeout',
        type=float,
        default=None,
        help='Max time in seconds to complete motion goal before returning. None is interpreted as an infinite timeout.',
    )
    args = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])

    try:
        rclpy.init()
        node = rclpy.create_node('go_to_cartesian_pose_py')

        limb = Limb(node)

        traj_options = TrajectoryOptions()
        traj_options.interpolation_type = TrajectoryOptions.CARTESIAN
        traj = MotionTrajectory(node, trajectory_options=traj_options, limb=limb)

        wpt_opts = MotionWaypointOptions(
            node,
            max_linear_speed=args.linear_speed,
            max_linear_accel=args.linear_accel,
            max_rotational_speed=args.rotational_speed,
            max_rotational_accel=args.rotational_accel,
            max_joint_speed_ratio=1.0,
        )
        waypoint = MotionWaypoint(node, options=wpt_opts.to_msg(), limb=limb)

        joint_names = limb.joint_names()

        if args.joint_angles and len(args.joint_angles) != len(joint_names):
            node.get_logger().error('len(joint_angles) does not match len(joint_names!)')
            return None

        if args.position is None and args.orientation is None and args.relative_pose is None:
            if args.joint_angles:
                waypoint.set_joint_angles(args.joint_angles, args.tip_name, joint_names)
            else:
                node.get_logger().info('No Cartesian pose or joint angles given. Using default')
                waypoint.set_joint_angles(joint_angles=None, active_endpoint=args.tip_name)
        else:
            endpoint_state = limb.tip_state(args.tip_name)
            if endpoint_state is None:
                node.get_logger().error(f'Endpoint state not found with tip name {args.tip_name}')
                return None
            pose = endpoint_state.pose

            if args.relative_pose is not None:
                if len(args.relative_pose) != 6:
                    node.get_logger().error('Relative pose needs to have 6 elements (x,y,z,roll,pitch,yaw)')
                    return None

                # Build the relative transform as a KDL frame (same as before,
                # PyKDL is still available and handles the frame composition cleanly)
                rot = PyKDL.Rotation.RPY(args.relative_pose[3], args.relative_pose[4], args.relative_pose[5])
                trans = PyKDL.Vector(args.relative_pose[0], args.relative_pose[1], args.relative_pose[2])
                f2 = PyKDL.Frame(rot, trans)

                # Convert current pose to KDL frame, compose, convert back —
                # replacing posemath.fromMsg / posemath.toMsg with our helpers
                if args.in_tip_frame:
                    pose = kdl_to_pose(pose_to_kdl(pose) * f2)
                else:
                    pose = kdl_to_pose(f2 * pose_to_kdl(pose))
            else:
                if args.position is not None and len(args.position) == 3:
                    pose.position.x = args.position[0]
                    pose.position.y = args.position[1]
                    pose.position.z = args.position[2]
                if args.orientation is not None and len(args.orientation) == 4:
                    pose.orientation.x = args.orientation[0]
                    pose.orientation.y = args.orientation[1]
                    pose.orientation.z = args.orientation[2]
                    pose.orientation.w = args.orientation[3]

            poseStamped = PoseStamped()
            poseStamped.pose = pose

            if not args.joint_angles:
                joint_angles = limb.joint_ordered_angles()
                waypoint.set_cartesian_pose(poseStamped, args.tip_name, joint_angles)
            else:
                waypoint.set_cartesian_pose(poseStamped, args.tip_name, args.joint_angles)

        node.get_logger().info(f'Sending waypoint: \n{waypoint.to_string()}')

        traj.append_waypoint(waypoint.to_msg())

        result = traj.send_trajectory(timeout=args.timeout)
        if result is None:
            node.get_logger().error('Trajectory FAILED to send')
            return

        num_waypoints = len(traj.to_msg().waypoints)
        if result.result or result.last_successful_waypoint >= num_waypoints - 1:
            node.get_logger().info('Motion controller successfully finished the trajectory!')
        else:
            node.get_logger().error(f'Motion controller failed to complete the trajectory with error {result.error_id}')
    except Exception as e:
        if 'node' in dir():
            node.get_logger().error(f'Error: {str(e)}')
        else:
            print(f'Error before node init: {str(e)}')
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()
