"""
R7 Gymnasium Environment for Two-Wheeled Self-Balancing Robot (TWSBR).
Features:
- Exact nonlinear electro-mechanical dynamics from R4 (TWSBRDynamics)
- Realistic sensor suite + 2-state Kalman Filter (R5) inside the loop -> Sim-to-Real ready
- Domain Randomization (mass, CoM height, motor gain, damping, deadzone, noise, delay, pushes)
- Strictly separable Train / Validation / Test modes (zero data leakage)
"""

from __future__ import annotations

import copy
from typing import Any, Dict, Optional, Tuple

import gymnasium as gym
from gymnasium import spaces
import numpy as np

from modeling.twsbr_dynamics import RobotParams, TWSBRDynamics
from simulation.controllers.state_estimator import (
    PitchKalmanFilter,
    SensorNoiseConfig,
    SensorSuite,
)


class TWSBREnv(gym.Env):
    """Continuous-control Gymnasium environment for TWSBR balancing & tracking."""

    metadata = {"render_modes": []}

    def __init__(
        self,
        domain_randomization: bool = True,
        max_steps: int = 800,           # 4.0 seconds at 200 Hz
        use_kalman_obs: bool = True,
        seed: int = 42,
    ):
        super().__init__()
        self.base_params = RobotParams.from_yaml()
        self.domain_randomization = domain_randomization
        self.max_steps = max_steps
        self.use_kalman_obs = use_kalman_obs
        self.theta_fail = np.deg2rad(45.0)
        self.x_limit = 2.5

        # Observation: [theta_n, theta_dot_n, e_x_n, e_v_n, u_prev_n, sin(theta), cos(theta)-1]
        self.observation_space = spaces.Box(
            low=-1.5, high=1.5, shape=(7,), dtype=np.float32
        )
        # Continuous normalized motor voltage action in [-1, 1] -> [-u_max, +u_max]
        self.action_space = spaces.Box(
            low=-1.0, high=1.0, shape=(1,), dtype=np.float32
        )

        self.rng = np.random.default_rng(seed)
        self.params = copy.deepcopy(self.base_params)
        self.dyn = TWSBRDynamics(self.params)
        self.sensors = SensorSuite(SensorNoiseConfig(), seed=seed)
        self.kf = PitchKalmanFilter(dt=self.base_params.dt)

        self.state = np.zeros(4, dtype=np.float64)
        self.est_state = np.zeros(4, dtype=np.float64)
        self.u_prev = 0.0
        self.step_count = 0
        self.x_ref = 0.0
        self.v_ref = 0.0
        self.push_start_step = -1
        self.push_end_step = -1
        self.push_force = 0.0
        self.ref_switch_step = -1
        self.ref_target_x = 0.0

    def _randomize_domain(self) -> None:
        p = copy.deepcopy(self.base_params)
        if self.domain_randomization:
            # Randomize within training range (note: +50% payload in Test T3 is strictly OOD!)
            m_scale = float(self.rng.uniform(0.85, 1.35))
            l_scale = float(self.rng.uniform(0.90, 1.15))
            p.m_p *= m_scale
            p.l *= l_scale
            p.i_p *= m_scale * (l_scale ** 2)
            p.r_a *= float(self.rng.uniform(0.88, 1.12))
            p.k_t *= float(self.rng.uniform(0.90, 1.10))
            p.k_e = p.k_t
            p.b_w *= float(self.rng.uniform(0.7, 1.5))
            p.b_p *= float(self.rng.uniform(0.7, 1.5))
            p.pwm_deadzone_v = float(self.rng.uniform(0.0, 0.35))

            delay = int(self.rng.choice([0, 1]))
            s_cfg = SensorNoiseConfig(
                accel_angle_std=float(self.rng.uniform(0.002, 0.005)),
                gyro_noise_std=float(self.rng.uniform(0.003, 0.008)),
                gyro_bias_init=float(self.rng.uniform(-0.025, 0.025)),
                delay_steps=delay,
            )
        else:
            s_cfg = SensorNoiseConfig(delay_steps=1)

        self.params = p
        self.dyn = TWSBRDynamics(self.params)
        self.sensors = SensorSuite(s_cfg, seed=int(self.rng.integers(0, 1_000_000)))
        self.kf = PitchKalmanFilter(dt=self.params.dt)

    @staticmethod
    def build_obs(
        est_state: np.ndarray,
        x_ref: float,
        v_ref: float,
        u_prev: float,
        u_max: float,
    ) -> np.ndarray:
        """Exact normalized observation vector shared by training, SIL, ROS 2, and ESP32."""
        x, x_dot, theta, theta_dot = est_state
        obs = np.array(
            [
                np.clip(theta / 0.785398, -1.5, 1.5),
                np.clip(theta_dot / 6.0, -1.5, 1.5),
                np.clip((x - x_ref) / 1.0, -1.5, 1.5),
                np.clip((x_dot - v_ref) / 1.5, -1.5, 1.5),
                np.clip(u_prev / u_max, -1.0, 1.0),
                np.sin(theta),
                np.cos(theta) - 1.0,
            ],
            dtype=np.float32,
        )
        return obs

    def reset(
        self,
        *,
        seed: Optional[int] = None,
        options: Optional[Dict[str, Any]] = None,
    ) -> Tuple[np.ndarray, Dict[str, Any]]:
        super().reset(seed=seed)
        if seed is not None:
            self.rng = np.random.default_rng(seed)

        self._randomize_domain()
        opts = options or {}

        if "init_state" in opts:
            self.state = np.asarray(opts["init_state"], dtype=np.float64).copy()
        else:
            theta0 = float(self.rng.uniform(-np.deg2rad(18.0), np.deg2rad(18.0)))
            theta_dot0 = float(self.rng.uniform(-0.4, 0.4))
            x_dot0 = float(self.rng.uniform(-0.15, 0.15))
            self.state = np.array([0.0, x_dot0, theta0, theta_dot0], dtype=np.float64)

        self.sensors.reset(self.state, seed=int(self.rng.integers(0, 1_000_000)))
        self.kf.reset(x0=self.state[0], theta0=self.state[2])
        self.est_state = self.state.copy()
        self.u_prev = 0.0
        self.step_count = 0
        self.x_ref = float(opts.get("x_ref", 0.0))
        self.v_ref = float(opts.get("v_ref", 0.0))

        # Schedule random push disturbance & optional reference step during DR training
        if self.domain_randomization and "no_random_events" not in opts:
            if self.rng.random() < 0.75:
                self.push_start_step = int(self.rng.integers(150, 550))
                self.push_end_step = self.push_start_step + int(self.rng.integers(12, 24))
                self.push_force = float(self.rng.uniform(-0.9, 0.9))
            else:
                self.push_start_step = -1
                self.push_force = 0.0

            if self.rng.random() < 0.50:
                self.ref_switch_step = int(self.rng.integers(120, 420))
                self.ref_target_x = float(self.rng.uniform(-0.6, 0.6))
            else:
                self.ref_switch_step = -1
                self.ref_target_x = 0.0
        else:
            self.push_start_step = -1
            self.push_force = 0.0
            self.ref_switch_step = -1
            self.ref_target_x = self.x_ref

        obs = self.build_obs(self.est_state, self.x_ref, self.v_ref, self.u_prev, self.params.u_max)
        return obs, {}

    def step(
        self, action: np.ndarray
    ) -> Tuple[np.ndarray, float, bool, bool, Dict[str, Any]]:
        self.step_count += 1

        if self.ref_switch_step > 0 and self.step_count == self.ref_switch_step:
            self.x_ref = self.ref_target_x

        f_ext = (
            self.push_force
            if (self.push_start_step <= self.step_count < self.push_end_step)
            else 0.0
        )

        a = float(np.clip(np.asarray(action, dtype=np.float64).reshape(-1)[0], -1.0, 1.0))
        u_cmd = a * self.params.u_max
        prev_xdot = self.state[1]

        self.state, i_tot = self.dyn.step_rk4(
            self.state, u_cmd, dt=self.params.dt, f_ext=f_ext, substeps=2
        )
        x_acc = (self.state[1] - prev_xdot) / self.params.dt

        if self.use_kalman_obs:
            x_m, th_acc, gyro_m = self.sensors.measure(self.state, dt=self.params.dt, x_acc=x_acc)
            self.est_state = self.kf.update(x_m, th_acc, gyro_m)
        else:
            self.est_state = self.state.copy()

        x, x_dot, theta, theta_dot = self.state
        e_x = x - self.x_ref
        e_v = x_dot - self.v_ref
        u_norm = u_cmd / self.params.u_max
        du_norm = (u_cmd - self.u_prev) / self.params.u_max

        # Physically grounded shaped reward (encourages upright stability, tracking & smooth torque)
        reward = (
            1.5
            - 12.0 * (theta ** 2)
            - 0.45 * (theta_dot ** 2)
            - 2.2 * (e_x ** 2)
            - 0.25 * (e_v ** 2)
            - 0.04 * (u_norm ** 2)
            - 0.30 * (du_norm ** 2)
        )

        fallen = abs(theta) > self.theta_fail or abs(x) > self.x_limit
        if fallen:
            reward -= 100.0

        terminated = bool(fallen)
        truncated = bool(self.step_count >= self.max_steps and not terminated)

        self.u_prev = u_cmd
        obs = self.build_obs(self.est_state, self.x_ref, self.v_ref, self.u_prev, self.params.u_max)
        info = {
            "true_state": self.state.copy(),
            "u_cmd": u_cmd,
            "current_total_A": i_tot,
            "fallen": fallen,
        }
        return obs, float(reward), terminated, truncated, info
