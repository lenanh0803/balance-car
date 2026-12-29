"""
R6 Advanced Controller 1: Discrete-time LQR / LQI synthesized from linearized Bond Graph model.
Also exposes the Riccati Lyapunov matrix P for the independent Safety Shield (R7).
"""

from __future__ import annotations

from typing import Optional
import numpy as np
from scipy.linalg import solve_discrete_are

from modeling.twsbr_dynamics import RobotParams, TWSBRDynamics


class LQRController:
    """Discrete-time LQR with optional small integral position action (LQI)."""

    def __init__(
        self,
        params: Optional[RobotParams] = None,
        q_diag: tuple[float, float, float, float] = (35.0, 4.0, 120.0, 8.0),
        r_weight: float = 0.25,
        ki_x: float = 0.0,
    ):
        self.params = params if params is not None else RobotParams.from_yaml()
        self.dyn = TWSBRDynamics(self.params)
        self.Ad, self.Bd = self.dyn.discretize(self.params.dt)

        self.Q = np.diag(q_diag).astype(np.float64)
        self.R = np.array([[r_weight]], dtype=np.float64)
        self.P = solve_discrete_are(self.Ad, self.Bd, self.Q, self.R)
        self.K = np.linalg.solve(self.R + self.Bd.T @ self.P @ self.Bd, self.Bd.T @ self.P @ self.Ad)
        self.ki_x = float(ki_x)
        self.int_x = 0.0

    def reset(self) -> None:
        self.int_x = 0.0

    def compute(
        self,
        state: np.ndarray,
        x_ref: float = 0.0,
        v_ref: float = 0.0,
    ) -> float:
        err = np.array([state[0] - x_ref, state[1] - v_ref, state[2], state[3]], dtype=np.float64)
        u_lqr = float(-(self.K @ err)[0])
        if self.ki_x > 0.0:
            self.int_x = float(np.clip(self.int_x + (state[0] - x_ref) * self.params.dt, -1.0, 1.0))
            u_lqr -= self.ki_x * self.int_x
        return float(np.clip(u_lqr, -self.params.u_max, self.params.u_max))

    def lyapunov_value(self, state: np.ndarray, x_ref: float = 0.0, v_ref: float = 0.0) -> float:
        """Compute quadratic Lyapunov energy V(e) = e^T P e (pitch-weighted)."""
        err = np.array([state[0] - x_ref, state[1] - v_ref, state[2], state[3]], dtype=np.float64)
        return float(err @ self.P @ err)
