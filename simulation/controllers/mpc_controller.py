"""
R6 Advanced Controller 2: Constrained Receding-Horizon Linear MPC.
Solves dense quadratic program at each control step with:
- Hard input bounds: |u_k| <= u_max
- Input slew-rate penalty: (u_k - u_{k-1})^2
- Terminal cost P_f from Discrete Algebraic Riccati Equation (guarantees stability)
Uses warm-started projected Nesterov Accelerated Gradient (FISTA) -> fast, dependency-free, deterministic!
"""

from __future__ import annotations

from typing import Optional
import numpy as np
from scipy.linalg import solve_discrete_are

from modeling.twsbr_dynamics import RobotParams, TWSBRDynamics


class LinearMPCController:
    """Constrained Linear MPC with warm-started FISTA box-QP solver."""

    def __init__(
        self,
        params: Optional[RobotParams] = None,
        horizon_p: int = 20,
        horizon_c: int = 8,
        q_diag: tuple[float, float, float, float] = (35.0, 4.0, 140.0, 10.0),
        r_weight: float = 0.25,
        r_du: float = 0.12,
        n_iters: int = 35,
    ):
        self.params = params if params is not None else RobotParams.from_yaml()
        self.dyn = TWSBRDynamics(self.params)
        self.Ad, self.Bd = self.dyn.discretize(self.params.dt)
        self.Np = horizon_p
        self.Nc = horizon_c
        self.n_iters = n_iters
        self.u_max = self.params.u_max

        self.Q = np.diag(q_diag).astype(np.float64)
        self.R = np.array([[r_weight]], dtype=np.float64)
        self.P_f = solve_discrete_are(self.Ad, self.Bd, self.Q, self.R)

        # Build condensed prediction matrices: X = Sx * x0 + Su * U_c
        # Control moves U_c = [u_0, ..., u_{Nc-1}], held constant for k >= Nc
        n = 4
        Sx = np.zeros((n * self.Np, n), dtype=np.float64)
        Su = np.zeros((n * self.Np, self.Nc), dtype=np.float64)

        A_pow = np.eye(n)
        for k in range(self.Np):
            A_pow = self.Ad @ A_pow
            Sx[k * n : (k + 1) * n, :] = A_pow
            for j in range(min(k + 1, self.Nc)):
                if j < self.Nc - 1:
                    Ap = np.linalg.matrix_power(self.Ad, k - j)
                    Su[k * n : (k + 1) * n, j : j + 1] = Ap @ self.Bd
                else:
                    # Hold last move u_{Nc-1} from step Nc-1 through k
                    acc = np.zeros((n, 1))
                    for m in range(j, k + 1):
                        acc += np.linalg.matrix_power(self.Ad, k - m) @ self.Bd
                    Su[k * n : (k + 1) * n, j : j + 1] = acc

        # Block-diagonal state weight Q_bar
        Q_blocks = [self.Q] * (self.Np - 1) + [self.P_f]
        Q_bar = np.zeros((n * self.Np, n * self.Np), dtype=np.float64)
        for k, Qk in enumerate(Q_blocks):
            Q_bar[k * n : (k + 1) * n, k * n : (k + 1) * n] = Qk

        # Input weight & slew-rate difference matrix D
        R_bar = np.eye(self.Nc) * r_weight
        D = np.eye(self.Nc)
        for k in range(1, self.Nc):
            D[k, k - 1] = -1.0
        self.r_du = r_du

        # Condensed QP: min 0.5 * U^T H U + g(x0, u_prev)^T U   s.t. |U| <= u_max
        self.H = 2.0 * (Su.T @ Q_bar @ Su + R_bar + r_du * (D.T @ D))
        self.F_x = 2.0 * (Su.T @ Q_bar @ Sx)
        # Lipschitz constant L = largest eigenvalue of H
        eig_max = float(np.max(np.linalg.eigvalsh(self.H)))
        self.step_size = 1.0 / max(eig_max, 1e-6)

        self.reset()

    def reset(self) -> None:
        self.u_prev = 0.0
        self.U_warm = np.zeros(self.Nc, dtype=np.float64)

    def compute(
        self,
        state: np.ndarray,
        x_ref: float = 0.0,
        v_ref: float = 0.0,
    ) -> float:
        err = np.array([state[0] - x_ref, state[1] - v_ref, state[2], state[3]], dtype=np.float64)
        g = self.F_x @ err
        g[0] -= 2.0 * self.r_du * self.u_prev

        # Warm-start shifted from previous solution
        U = np.empty_like(self.U_warm)
        U[:-1] = self.U_warm[1:]
        U[-1] = self.U_warm[-1]

        # Projected Nesterov Accelerated Gradient (FISTA)
        Y = U.copy()
        t_k = 1.0
        u_lim = self.u_max
        lr = self.step_size
        for _ in range(self.n_iters):
            grad = self.H @ Y + g
            U_next = np.clip(Y - lr * grad, -u_lim, u_lim)
            t_next = 0.5 * (1.0 + np.sqrt(1.0 + 4.0 * t_k * t_k))
            Y = U_next + ((t_k - 1.0) / t_next) * (U_next - U)
            U = U_next
            t_k = t_next

        self.U_warm = U
        self.u_prev = float(U[0])
        return self.u_prev
