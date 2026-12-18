"""Unit tests for sawyer_bringup robot.launch.py argument resolution and actions."""

import importlib.util
from pathlib import Path

import pytest
from launch.actions import IncludeLaunchDescription
from launch_ros.actions import Node


def _load_launch_module():
    path = Path(__file__).resolve().parents[1] / 'launch' / 'robot.launch.py'
    spec = importlib.util.spec_from_file_location('sawyer_robot_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_defaults_and_direct_modes():
    mod = _load_launch_module()
    defaults = mod.load_defaults()
    assert defaults['mode'] == 'vr'
    assert defaults['control'] == 'direct'

    for mode in ('vr', 'hand', 'policy'):
        actions = mod.build_actions({'mode': mode, 'control': 'direct'})
        assert len(actions) == 1
        assert isinstance(actions[0], Node)


def test_ros2_control_mode_includes_control_launch():
    mod = _load_launch_module()
    actions = mod.build_actions({'control': 'ros2_control', 'sim': 'true'})
    assert len(actions) == 1
    assert isinstance(actions[0], IncludeLaunchDescription)


def test_invalid_mode_and_control_rejected():
    mod = _load_launch_module()
    with pytest.raises(ValueError, match='mode'):
        mod.build_actions({'mode': 'invalid'})
    with pytest.raises(ValueError, match='control'):
        mod.build_actions({'control': 'invalid'})
