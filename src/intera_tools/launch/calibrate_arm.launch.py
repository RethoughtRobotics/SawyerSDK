# launch/calibrate_arm.launch.py
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(get_package_share_directory('intera_tools'), 'config', 'named_poses.yaml')
    return LaunchDescription([
        Node(
            package='intera_tools',
            executable='calibrate_arm',
            name='sdk_calibrate_arm_right',
            parameters=[config],
        )
    ])
