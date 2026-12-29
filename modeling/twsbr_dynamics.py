"""
Two-Wheeled Self-Balancing Robot (TWSBR) Core Physics & Bond Graph Dynamics.
ME6615 - Topic 5: Self-Learning Balancing Robot.

Provides:
1. Full 5-state Bond Graph nonlinear ODE: [x, x_dot, theta, theta_dot, i_a]
   (explicit electrical inductance L_a + gyrator GY + gearbox TF + reaction 0-junction + MTF)
2. Reduced 4-state Euler-Lagrange nonlinear ODE: [x, x_dot, theta, theta_dot] (L_a -> 0)
3. Analytical & Jacobian linearization around upright equilibrium (theta = 0)
4. Controllability & Observability checks + discrete-time ZOH conversion
"""

from __future__ import annotations

import copy
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, Optional, Tuple

import numpy as np
import yaml
from scipy.linalg import expm


@dataclass
class RobotParams:
    g: float = 9.81
    m_p: float = 0.50
    l: float = 0.082
    i_p: float = 0.00145
    b_p: float = 0.0008
    m_w: float = 0.10        # total mass of 2 wheels (65 mm)
    i_w: float = 5.28e-5     # total axial inertia of 2 wheels
    r: float = 0.0325
    d_w: float = 0.150
    b_w: float = 0.002       # total damping of 2 wheels (2 * b_w1)
    u_max: float = 11.1
    r_a: float = 6.5
    l_a: float = 0.0020
    k_t: float = 0.0118
    k_e: float = 0.0118
    gear_ratio: float = 34.0
    gear_eff: float = 0.78
    j_m: float = 1.2e-6
    b_m: float = 8.0e-7
    pwm_deadzone_v: float = 0.0  # set >0 when modeling uncompensated hardware friction
    dt: float = 0.005

    @classmethod
    def from_yaml(cls, path: str | Path | None = None) -> "RobotParams":
        if path is None:
            path = Path(__file__).resolve().parents[1] / "config" / "robot_params.yaml"
        with open(path, "r", encoding="utf-8") as f:
            cfg = yaml.safe_load(f)["robot"]
        b = cfg["body"]
        w = cfg["wheels"]
        m = cfg["motor"]
        s = cfg["sensors"]
        return cls(
            g=float(cfg["gravity"]),
            m_p=float(b["mass"]),
            l=float(b["com_height"]),
            i_p=float(b["inertia_pitch"]),
            b_p=float(b["damping_pitch"]),
            m_w=float(w["count"]) * float(w["mass_single"]),
            i_w=float(w["count"]) * float(w["inertia_single"]),
            r=float(w["radius"]),
            d_w=float(w["track_width"]),
            b_w=float(w["count"]) * float(w["damping_single"]),
            u_max=float(m["voltage_nominal"]),
            r_a=float(m["armature_resistance"]),
            l_a=float(m["armature_inductance"]),
            k_t=float(m["torque_constant"]),
            k_e=float(m["back_emf_constant"]),
            gear_ratio=float(m["gear_ratio"]),
            gear_eff=float(m["gear_efficiency"]),
            j_m=float(m["rotor_inertia"]),
            b_m=float(m["motor_damping"]),
            pwm_deadzone_v=0.0,
            dt=float(s["dt"]),
        )

    def with_payload(self, extra_mass: float, mount_height: float = 0.220) -> "RobotParams":
        """Return a new RobotParams representing a payload mounted on the top deck."""
        p = copy.deepcopy(self)
        if extra_mass <= 0.0:
            return p
        m_new = p.m_p + extra_mass
        l_new = (p.m_p * p.l + extra_mass * mount_height) / m_new
        # Parallel-axis theorem for combined pitch inertia about new CoM
        i_body_about_new = p.i_p + p.m_p * (l_new - p.l) ** 2
        i_load_about_new = extra_mass * (mount_height - l_new) ** 2
        p.m_p = m_new
        p.l = l_new
        p.i_p = i_body_about_new + i_load_about_new
        return p

    @property
    def j_eq(self) -> float:
        """Total reflected rotor inertia of 2 motors at the wheel shaft [kg*m^2]."""
        return 2.0 * (self.gear_ratio ** 2) * self.j_m

    @property
    def alpha(self) -> float:
        """Voltage-to-wheel-torque gain for 2 motors [N*m/V]."""
        return 2.0 * self.gear_eff * self.gear_ratio * self.k_t / self.r_a

    @property
    def beta(self) -> float:
        """Total back-EMF + viscous motor damping at wheel shaft [N*m*s/rad]."""
        n2 = self.gear_ratio ** 2
        return (2.0 * self.gear_eff * n2 * self.k_t * self.k_e / self.r_a) + (2.0 * n2 * self.b_m)


class TWSBRDynamics:
    """Electro-mechanical dynamics derived from Bond Graph (5-state) & Euler-Lagrange (4-state)."""

    def __init__(self, params: Optional[RobotParams] = None):
        self.p = params if params is not None else RobotParams.from_yaml()

    def _apply_deadzone(self, u: float) -> float:
        u = float(np.clip(u, -self.p.u_max, self.p.u_max))
        dz = self.p.pwm_deadzone_v
        if dz <= 0.0:
            return u
        if abs(u) <= dz:
            return 0.0
        return float(np.sign(u) * (abs(u) - dz) * (self.p.u_max / (self.p.u_max - dz)))

    def mass_matrix(self, theta: float) -> np.ndarray:
        p = self.p
        j_eq = p.j_eq
        m11 = p.m_p + p.m_w + (p.i_w + j_eq) / (p.r ** 2)
        m12 = p.m_p * p.l * np.cos(theta) - j_eq / p.r
        m22 = p.i_p + p.m_p * (p.l ** 2) + j_eq
        return np.array([[m11, m12], [m12, m22]], dtype=np.float64)

    def bond_graph_5state_ode(
        self, state5: np.ndarray, u_cmd: float, f_ext: float = 0.0
    ) -> np.ndarray:
        """
        Full 5-state Bond Graph ODE:
          state5 = [x, x_dot, theta, theta_dot, i_a]
        Explicitly integrates armature current i_a (p_a = L_a * i_a).
        """
        p = self.p
        x, x_dot, theta, theta_dot, i_a = state5
        u = self._apply_deadzone(u_cmd)

        omega_rel = (x_dot / p.r) - theta_dot
        # Electrical domain (1-junction i_a): L_a * di_a/dt = u - R_a*i_a - K_e*N*omega_rel
        di_a = (u - p.r_a * i_a - p.k_e * p.gear_ratio * omega_rel) / p.l_a

        # Gearbox output torque at 0-junction (2 motors)
        tau_w = (2.0 * p.gear_eff * p.gear_ratio * p.k_t * i_a) - (
            2.0 * (p.gear_ratio ** 2) * p.b_m * omega_rel
        )

        M = self.mass_matrix(theta)
        rhs1 = (
            p.m_p * p.l * np.sin(theta) * (theta_dot ** 2)
            + (tau_w / p.r)
            - (p.b_w / (p.r ** 2)) * x_dot
            + f_ext
        )
        rhs2 = (
            p.m_p * p.g * p.l * np.sin(theta)
            - tau_w
            - p.b_p * theta_dot
            + f_ext * p.l * np.cos(theta)
        )
        acc = np.linalg.solve(M, np.array([rhs1, rhs2], dtype=np.float64))
        return np.array([x_dot, acc[0], theta_dot, acc[1], di_a], dtype=np.float64)

    def euler_lagrange_4state_ode(
        self, state4: np.ndarray, u_cmd: float, f_ext: float = 0.0
    ) -> Tuple[np.ndarray, float]:
        """
        Reduced 4-state Euler-Lagrange ODE (quasi-static electrical L_a -> 0):
          state4 = [x, x_dot, theta, theta_dot]
        Returns: (dstate4_dt, total_motor_current_2motors)
        """
        p = self.p
        x, x_dot, theta, theta_dot = state4
        u = self._apply_deadzone(u_cmd)

        omega_rel = (x_dot / p.r) - theta_dot
        i_single = (u - p.k_e * p.gear_ratio * omega_rel) / p.r_a
        tau_w = p.alpha * u - p.beta * omega_rel

        M = self.mass_matrix(theta)
        rhs1 = (
            p.m_p * p.l * np.sin(theta) * (theta_dot ** 2)
            + (tau_w / p.r)
            - (p.b_w / (p.r ** 2)) * x_dot
            + f_ext
        )
        rhs2 = (
            p.m_p * p.g * p.l * np.sin(theta)
            - tau_w
            - p.b_p * theta_dot
            + f_ext * p.l * np.cos(theta)
        )
        acc = np.linalg.solve(M, np.array([rhs1, rhs2], dtype=np.float64))
        return np.array([x_dot, acc[0], theta_dot, acc[1]], dtype=np.float64), 2.0 * i_single

    def step_rk4(
        self,
        state4: np.ndarray,
        u_cmd: float,
        dt: Optional[float] = None,
        f_ext: float = 0.0,
        substeps: int = 2,
    ) -> Tuple[np.ndarray, float]:
        """Integrate 4-state nonlinear dynamics using fixed-step RK4."""
        h = (self.p.dt if dt is None else dt) / substeps
        s = np.asarray(state4, dtype=np.float64).copy()
        i_tot = 0.0
        for _ in range(substeps):
            k1, i1 = self.euler_lagrange_4state_ode(s, u_cmd, f_ext)
            k2, _ = self.euler_lagrange_4state_ode(s + 0.5 * h * k1, u_cmd, f_ext)
            k3, _ = self.euler_lagrange_4state_ode(s + 0.5 * h * k2, u_cmd, f_ext)
            k4, _ = self.euler_lagrange_4state_ode(s + h * k3, u_cmd, f_ext)
            s = s + (h / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)
            i_tot = i1
        return s, i_tot

    def step_bond_graph_5state_rk4(
        self,
        state5: np.ndarray,
        u_cmd: float,
        dt: Optional[float] = None,
        f_ext: float = 0.0,
        substeps: int = 20,
    ) -> np.ndarray:
        """Integrate stiff 5-state Bond Graph ODE (tau_e = 0.78 ms -> small substeps)."""
        h = (self.p.dt if dt is None else dt) / substeps
        s = np.asarray(state5, dtype=np.float64).copy()
        for _ in range(substeps):
            k1 = self.bond_graph_5state_ode(s, u_cmd, f_ext)
            k2 = self.bond_graph_5state_ode(s + 0.5 * h * k1, u_cmd, f_ext)
            k3 = self.bond_graph_5state_ode(s + 0.5 * h * k2, u_cmd, f_ext)
            k4 = self.bond_graph_5state_ode(s + h * k3, u_cmd, f_ext)
            s = s + (h / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)
        return s

    def linearize(self) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """
        Analytical linearization of 4-state model around x_eq = [0, 0, 0, 0], u_eq = 0.
        Returns continuous-time (A, B, B_dist).
        """
        p = self.p
        M0 = self.mass_matrix(0.0)
        Minv = np.linalg.inv(M0)

        # Partial derivatives of RHS = [rhs1, rhs2]^T wrt [x, x_dot, theta, theta_dot]
        # rhs1 = (alpha/r)*u - ((beta + b_w)/r^2)*x_dot + (beta/r)*theta_dot + f_ext
        # rhs2 = M_p*g*l*theta - alpha*u + (beta/r)*x_dot - (beta + b_p)*theta_dot + l*f_ext
        d_rhs_dx = np.array(
            [
                [0.0, -(p.beta + p.b_w) / (p.r ** 2), 0.0, p.beta / p.r],
                [0.0, p.beta / p.r, p.m_p * p.g * p.l, -(p.beta + p.b_p)],
            ],
            dtype=np.float64,
        )
        d_rhs_du = np.array([[p.alpha / p.r], [-p.alpha]], dtype=np.float64)
        d_rhs_df = np.array([[1.0], [p.l]], dtype=np.float64)

        acc_x = Minv @ d_rhs_dx
        acc_u = Minv @ d_rhs_du
        acc_f = Minv @ d_rhs_df

        A = np.zeros((4, 4), dtype=np.float64)
        A[0, 1] = 1.0
        A[1, :] = acc_x[0, :]
        A[2, 3] = 1.0
        A[3, :] = acc_x[1, :]

        B = np.zeros((4, 1), dtype=np.float64)
        B[1, 0] = acc_u[0, 0]
        B[3, 0] = acc_u[1, 0]

        B_dist = np.zeros((4, 1), dtype=np.float64)
        B_dist[1, 0] = acc_f[0, 0]
        B_dist[3, 0] = acc_f[1, 0]
        return A, B, B_dist

    def discretize(self, dt: Optional[float] = None) -> Tuple[np.ndarray, np.ndarray]:
        """Exact Zero-Order Hold (ZOH) discretization of (A, B)."""
        Ts = self.p.dt if dt is None else dt
        A, B, _ = self.linearize()
        n = A.shape[0]
        m = B.shape[1]
        aug = np.zeros((n + m, n + m), dtype=np.float64)
        aug[:n, :n] = A * Ts
        aug[:n, n:] = B * Ts
        M_exp = expm(aug)
        return M_exp[:n, :n], M_exp[:n, n:]

    def system_analysis(self) -> Dict[str, object]:
        """Compute eigenvalues, controllability, and observability ranks."""
        A, B, _ = self.linearize()
        eigvals = np.linalg.eigvals(A)
        C_mat = np.hstack([B, A @ B, (A @ A) @ B, (A @ A @ A) @ B])
        # Measured outputs: x (encoder) and theta (IMU) -> C_obs
        C_obs = np.array([[1, 0, 0, 0], [0, 0, 1, 0]], dtype=np.float64)
        O_mat = np.vstack([C_obs, C_obs @ A, C_obs @ (A @ A), C_obs @ (A @ A @ A)])
        return {
            "A": A,
            "B": B,
            "eigenvalues": eigvals,
            "controllability_rank": int(np.linalg.matrix_rank(C_mat)),
            "observability_rank": int(np.linalg.matrix_rank(O_mat)),
        }
