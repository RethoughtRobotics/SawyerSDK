"""Bounded least-squares differential IK with nullspace posture regularization."""

import numpy as np
from scipy.optimize import lsq_linear

from .settings import DEFAULTS, HOME_JOINTS, LIMITS


class BoundedLeastSquaresIK:
    """Solve for joint velocities tracking a 6-D twist subject to velocity and position limits."""

    def __init__(
        self,
        damping: float = DEFAULTS['damping'],
        nullspace_gain: float = DEFAULTS['nullspace_gain'],
        limit_margin: float = DEFAULTS['limit_margin'],
        posture: np.ndarray | None = None,
    ):
        self.damping = float(damping)
        self.nullspace_gain = float(nullspace_gain)
        self.limit_margin = float(limit_margin)
        self.posture = np.asarray(HOME_JOINTS if posture is None else posture, dtype=np.float64)
        self.q_low = np.asarray(LIMITS.position_low, dtype=np.float64) + self.limit_margin
        self.q_high = np.asarray(LIMITS.position_high, dtype=np.float64) - self.limit_margin
        self.v_max = np.asarray(LIMITS.velocity, dtype=np.float64)

    def solve(self, jacobian: np.ndarray, twist: np.ndarray, q: np.ndarray, dt: float) -> np.ndarray:
        """Compute bounded joint velocity vector (7,) tracking `twist` (6,) over step `dt`."""
        J = np.asarray(jacobian, dtype=np.float64)
        v = np.asarray(twist, dtype=np.float64)
        q = np.asarray(q, dtype=np.float64)
        n = J.shape[1]

        # Enforce both velocity limits and one-step position limit bounds.
        lo = np.maximum(-self.v_max, (self.q_low - q) / max(dt, 1e-3))
        hi = np.minimum(self.v_max, (self.q_high - q) / max(dt, 1e-3))
        lo = np.minimum(lo, hi)

        # Augmented least-squares: [J; lam*I; w_n*I] qdot = [v; 0; w_n*(q_home - q)]
        A = np.vstack([J, self.damping * np.eye(n), self.nullspace_gain * np.eye(n)])
        b = np.concatenate([v, np.zeros(n), self.nullspace_gain * (self.posture - q)])
        result = lsq_linear(A, b, bounds=(lo, hi), method='trf')
        return result.x
