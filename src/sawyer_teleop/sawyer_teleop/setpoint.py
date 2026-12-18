"""Acceleration- and velocity-limited joint setpoint generator for smooth command streaming."""

from dataclasses import dataclass

import numpy as np


@dataclass
class Setpoint:
    position: np.ndarray
    velocity: np.ndarray
    acceleration: np.ndarray


class JointSetpointGenerator:
    """Integrate target joint velocities smoothly within position, velocity, and acceleration bounds."""

    def __init__(self, position_low, position_high, velocity_max, acceleration_max, dt: float):
        self.q_low = np.asarray(position_low, dtype=np.float64)
        self.q_high = np.asarray(position_high, dtype=np.float64)
        self.v_max = np.asarray(velocity_max, dtype=np.float64)
        self.a_max = np.asarray(acceleration_max, dtype=np.float64)
        self.dt = float(dt)
        self.dof = len(self.v_max)
        self.state = Setpoint(np.zeros(self.dof), np.zeros(self.dof), np.zeros(self.dof))

    def reset(self, position) -> None:
        self.state = Setpoint(
            np.asarray(position, dtype=np.float64).copy(),
            np.zeros(self.dof),
            np.zeros(self.dof),
        )

    def step(self, target_velocity) -> Setpoint:
        v_des = np.clip(np.asarray(target_velocity, dtype=np.float64), -self.v_max, self.v_max)
        dv = np.clip(v_des - self.state.velocity, -self.a_max * self.dt, self.a_max * self.dt)
        v_next = self.state.velocity + dv
        q_next = np.clip(self.state.position + v_next * self.dt, self.q_low, self.q_high)
        v_eff = (q_next - self.state.position) / self.dt
        a_eff = (v_eff - self.state.velocity) / self.dt
        self.state = Setpoint(q_next, v_eff, a_eff)
        return self.state
