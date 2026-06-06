from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    moveit_config = (
        MoveItConfigsBuilder('sawyer', package_name='sawyer_moveit_config')
        .planning_pipelines(pipelines=['ompl', 'pilz_industrial_motion_planner'])
        .to_moveit_configs()
    )

    move_group_node = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        output='screen',
        parameters=[moveit_config.to_dict()],
        remappings=[
            ('/joint_states', '/robot/joint_states'),
            ('/right_arm/follow_joint_trajectory', '/robot/limb/right/follow_joint_trajectory'),
        ],
    )

    return LaunchDescription([move_group_node])
