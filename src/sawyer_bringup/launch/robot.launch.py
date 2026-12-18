"""Bringup launch file for Sawyer VR teleop, kinesthetic teaching, policy execution, and ros2_control.

Examples:
    ros2 launch sawyer_bringup robot.launch.py mode:=vr
    ros2 launch sawyer_bringup robot.launch.py mode:=hand
    ros2 launch sawyer_bringup robot.launch.py mode:=policy
    ros2 launch sawyer_bringup robot.launch.py control:=ros2_control sim:=true
"""

from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _default_config_path() -> Path:
    source = Path(__file__).resolve().parents[1] / 'config' / 'robot.yaml'
    if source.is_file():
        return source
    return Path(get_package_share_directory('sawyer_bringup')) / 'config' / 'robot.yaml'


def _default_vr_config_path() -> Path:
    source = Path(__file__).resolve().parents[2] / 'sawyer_teleop' / 'config' / 'vr.yaml'
    if source.is_file():
        return source
    return Path(get_package_share_directory('sawyer_teleop')) / 'config' / 'vr.yaml'


def _stringify(value: object) -> str:
    if value is None:
        return ''
    if isinstance(value, bool):
        return 'true' if value else 'false'
    return str(value)


def _read_yaml_mapping(path: Path) -> dict[str, str]:
    with open(path) as handle:
        data = yaml.safe_load(handle) or {}
    if not isinstance(data, dict):
        raise ValueError(f'Expected mapping in {path}, got {type(data).__name__}')
    return {str(k): _stringify(v) for k, v in data.items()}


def load_defaults(
    config_path: str | Path | None = None,
    vr_config_path: str | Path | None = None,
) -> dict[str, str]:
    """Load bringup defaults (robot.yaml) and VR/teleop defaults (vr.yaml)."""
    defaults = _read_yaml_mapping(_default_config_path())
    defaults.update(_read_yaml_mapping(_default_vr_config_path()))
    if config_path:
        defaults.update(_read_yaml_mapping(Path(config_path)))
    if vr_config_path:
        defaults.update(_read_yaml_mapping(Path(vr_config_path)))
    return defaults


def build_actions(
    params: dict[str, str],
    config_path: str | Path | None = None,
    vr_config_path: str | Path | None = None,
) -> list:
    """Build ROS 2 launch actions from robot.yaml + vr.yaml overlaid with launch arguments."""
    resolved = load_defaults(config_path, vr_config_path)
    for key, value in params.items():
        if value != '':
            resolved[key] = value

    mode = resolved['mode'].strip().lower()
    if mode not in ('vr', 'hand', 'policy'):
        raise ValueError(f"mode must be 'vr', 'hand', or 'policy', got '{mode}'")

    control = resolved['control'].strip().lower()
    if control not in ('direct', 'ros2_control'):
        raise ValueError(f"control must be 'direct' or 'ros2_control', got '{control}'")

    actions = []
    if control == 'ros2_control':
        control_launch = (
            Path(get_package_share_directory('sawyer_ros2_control')) / 'launch' / 'sawyer_control.launch.py'
        )
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(control_launch)),
                launch_arguments={
                    'use_mock_hardware': resolved['sim'],
                    'electric_gripper': resolved['electric_gripper'],
                }.items(),
            )
        )
    else:
        actions.append(
            Node(
                package='sawyer_teleop',
                executable='sawyer_teleop',
                name='sawyer_teleop',
                arguments=[
                    '--mode',
                    mode,
                    '--linear-speed',
                    resolved['linear_speed'],
                    '--angular-speed',
                    resolved['angular_speed'],
                ],
                output='screen',
            )
        )
    return actions


def _launch_setup(context, *args, **kwargs):
    keys = ('mode', 'control', 'electric_gripper', 'sim', 'linear_speed', 'angular_speed')
    params = {k: LaunchConfiguration(k).perform(context) for k in keys}
    config_path = LaunchConfiguration('config').perform(context) or None
    vr_config_path = LaunchConfiguration('vr_config').perform(context) or None
    return build_actions(params, config_path=config_path, vr_config_path=vr_config_path)


def generate_launch_description():
    """Generate bringup launch description for Sawyer."""
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value='', description='Optional robot.yaml override'),
        DeclareLaunchArgument('vr_config', default_value='', description='Optional vr.yaml override'),
        DeclareLaunchArgument('mode', default_value='', description='Teleop mode: vr, hand, or policy'),
        DeclareLaunchArgument('control', default_value='', description='Control backend: direct or ros2_control'),
        DeclareLaunchArgument('electric_gripper', default_value='', description='Include electric gripper in URDF'),
        DeclareLaunchArgument('sim', default_value='', description='Use mock_components/GenericSystem'),
        DeclareLaunchArgument('linear_speed', default_value='', description='Max linear TCP speed (m/s)'),
        DeclareLaunchArgument('angular_speed', default_value='', description='Max angular TCP speed (rad/s)'),
        OpaqueFunction(function=_launch_setup),
    ])
