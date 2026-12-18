"""Unit tests for sawyer_teleop kinematics, differential IK, and setpoint smoothing."""

import numpy as np
import pytest

from sawyer_teleop.differential_ik import BoundedLeastSquaresIK
from sawyer_teleop.setpoint import JointSetpointGenerator
from sawyer_teleop.settings import HOME_JOINTS, JOINTS, LIMITS, joint_names


def test_settings_and_joint_limits_match_sawyer_7dof():
    assert len(JOINTS) == 7
    assert joint_names() == [f'right_j{i}' for i in range(7)]
    assert len(HOME_JOINTS) == 7
    assert all(lo < hi for lo, hi in zip(LIMITS.position_low, LIMITS.position_high))


def test_bounded_ik_respects_velocity_and_position_bounds():
    ik = BoundedLeastSquaresIK()
    J = np.hstack([np.eye(6), np.zeros((6, 1))])
    q = np.array(HOME_JOINTS)
    qdot = ik.solve(J, np.array([10.0, 0.0, 0.0, 0.0, 0.0, 0.0]), q, dt=0.02)
    assert qdot.shape == (7,)
    assert np.all(np.abs(qdot) <= np.asarray(LIMITS.velocity) + 1e-6)
    q_next = q + qdot * 0.02
    assert np.all(q_next >= ik.q_low - 1e-6)
    assert np.all(q_next <= ik.q_high + 1e-6)


def test_setpoint_generator_enforces_acceleration_and_position_limits():
    gen = JointSetpointGenerator(
        LIMITS.position_low, LIMITS.position_high, LIMITS.velocity, LIMITS.acceleration, dt=0.01
    )
    gen.reset(HOME_JOINTS)
    sp = gen.step(np.full(7, 5.0))
    assert np.all(np.abs(sp.acceleration) <= np.asarray(LIMITS.acceleration) + 1e-6)
    assert np.all(sp.position >= np.asarray(LIMITS.position_low))
    assert np.all(sp.position <= np.asarray(LIMITS.position_high))


def test_kinematics_fk_and_jacobian_match_finite_differences():
    pytest.importorskip('pinocchio')
    from sawyer_teleop.kinematics import SawyerKinematics

    kin = SawyerKinematics()
    q = np.array(HOME_JOINTS)
    p0, _ = kin.fk(q)
    J = kin.jacobian(q)
    assert J.shape == (6, 7)
    eps = 1e-6
    for i in range(7):
        dq = np.zeros(7)
        dq[i] = eps
        p1, _ = kin.fk(q + dq)
        np.testing.assert_allclose((p1 - p0) / eps, J[:3, i], atol=1e-4)
