"""
R6 Baseline Controller: Cascade PID with Back-Calculation Anti-Windup & Filtered Derivative.
Outer loop: position/velocity (x, x_dot) -> desired pitch angle theta_ref (clamped).
Inner loop: pitch angle (theta, theta_dot) -> motor voltage u (with anti-windup).
"""

from __future__ import annotations

from dataclasses import dataclass
import numpy as np


@dataclass
class CascadePIDConfig:
    # Inner pitch loop (theta -> voltage u): positive theta needs positive u
    kp_theta: float = 52.0
    ki_theta: float = 110.0
    kd_theta: float = 4.8
    # Outer position/velocity loop (e_x, e_v -> theta_ref)
    kp_x: float = 0.22
    ki_x: float = 0.04
    kd_x: float = 0.20
    # Limits & anti-windup
    theta_ref_max: float = 0.21      # ~12 deg max lean command
    u_max: float = 11.1
    kb_inner: float = 8.0            # back-calculation tracking gain (inner loop)
    kb_outer: float = 2.0            # back-calculation tracking gain (outer loop)
    d_filter_alpha: float = 0.25     # derivative low-pass filter factor
    dt: float = 0.005


class CascadePIDController:
    """Hierarchical Cascade PID baseline with anti-windup."""

    def __init__(self, cfg: CascadePIDConfig | None = None):
        self.cfg = cfg if cfg is not None else CascadePIDConfig()
        self.reset()

    def reset(self) -> None:
        self.int_theta = 0.0
        self.int_x = 0.0
        self.prev_e_theta = 0.0
        self.d_theta_filt = 0.0

    def compute(
        self,
        state: np.ndarray,
        x_ref: float = 0.0,
        v_ref: float = 0.0,
    ) -> float:
        c = self.cfg
        x, x_dot, theta, theta_dot = state

        # Outer loop: positive position error (x_ref > x) requires leaning forward (theta_ref > 0)
        e_x = x_ref - x
        e_v = v_ref - x_dot
        theta_ref_raw = c.kp_x * e_x + c.ki_x * self.int_x + c.kd_x * e_v
        theta_ref = float(np.clip(theta_ref_raw, -c.theta_ref_max, c.theta_ref_max))
        # Outer anti-windup (back-calculation)
        self.int_x += (e_x + c.kb_outer * (theta_ref - theta_ref_raw)) * c.dt
        self.int_x = float(np.clip(self.int_x, -2.0, 2.0))

        # Inner loop: if theta > theta_ref (tilted forward relative to ref), accelerate forward (u > 0)
        e_theta = theta - theta_ref
        # Use measured theta_dot directly (less noisy than differentiating theta) + light LPF
        self.d_theta_filt = c.d_filter_alpha * theta_dot + (1.0 - c.d_filter_alpha) * self.d_theta_filt

        u_raw = c.kp_theta * e_theta + c.ki_theta * self.int_theta + c.kd_theta * self.d_theta_filt
        u_sat = float(np.clip(u_raw, -c.u_max, c.u_max))

        # Inner anti-windup (back-calculation prevents integral runaway during saturation)
        self.int_theta += (e_theta + c.kb_inner * (u_sat - u_raw) / max(c.ki_theta, 1e-6)) * c.dt
        self.int_theta = float(np.clip(self.int_theta, -0.5, 0.5))
        return u_sat
