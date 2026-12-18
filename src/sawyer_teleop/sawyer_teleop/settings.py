"""Configuration loader and Sawyer 7-DOF joint limit definitions."""

from dataclasses import dataclass
from pathlib import Path

import yaml

JOINTS = ('j0', 'j1', 'j2', 'j3', 'j4', 'j5', 'j6')


@dataclass(frozen=True)
class JointLimitTable:
    velocity: tuple[float, ...]
    acceleration: tuple[float, ...]
    position_low: tuple[float, ...]
    position_high: tuple[float, ...]

    def __post_init__(self):
        for name, values in vars(self).items():
            if len(values) != len(JOINTS):
                raise ValueError(f'teleop.yaml joint_limits.{name}: expected {len(JOINTS)} values, got {values}')


def joint_names(arm: str = 'right') -> list[str]:
    """Return Sawyer joint names in kinematic order."""
    return [f'{arm}_{joint}' for joint in JOINTS]


def _config_path(filename: str) -> Path:
    source = Path(__file__).resolve().parents[1] / 'config' / filename
    if source.exists():
        return source
    from ament_index_python.packages import get_package_share_directory

    return Path(get_package_share_directory('sawyer_teleop')) / 'config' / filename


with open(_config_path('teleop.yaml')) as _f:
    _settings = yaml.safe_load(_f)
with open(_config_path('vr.yaml')) as _f:
    _vr_settings = yaml.safe_load(_f) or {}

DEFAULTS = {**_settings['defaults'], **_vr_settings}
TCP_FRAME = str(_settings['tcp']['frame'])
TCP_OFFSET = tuple(float(x) for x in _settings['tcp']['offset'])
HOME_JOINTS = tuple(float(x) for x in _settings['home_joints'])
LIMITS = JointLimitTable(**{
    name: tuple(float(x) for x in values) for name, values in _settings['joint_limits'].items()
})
