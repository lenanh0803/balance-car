"""
R5: Sensor Modeling, Complementary Filter, and 2-State Kalman Filter.
Matches the discrete-time estimator implemented in firmware/esp32_twsbr/kalman_filter.h.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from typing import Tuple

import numpy as np


@dataclass
class SensorNoiseConfig:
    accel_angle_std: float = 0.0035   # [rad] (~0.20 deg)
    gyro_noise_std: float = 0.0050    # [rad/s] (~0.29 deg/s)
    gyro_bias_init: float = 0.015     # [rad/s] (~0.86 deg/s constant/drifting bias)
    gyro_bias_rw_std: float = 0.0002  # [rad/s/sqrt(s)] random walk
    encoder_cpr: int = 1496           # 11 PPR * 4 * 34 (GA25-370 280 RPM)
    wheel_radius: float = 0.0325      # [m] (65 mm rubber tire)
    delay_steps: int = 1              # 1 step = 5 ms latency


class SensorSuite:
    """Simulates MPU6050 IMU + 1496-CPR Quadrature Encoder (GA25-370) with latency."""

    def __init__(self, cfg: SensorNoiseConfig | None = None, seed: int = 42):
        self.cfg = cfg if cfg is not None else SensorNoiseConfig()
        self.rng = np.random.default_rng(seed)
        self.gyro_bias = self.cfg.gyro_bias_init
        self._buf: deque[Tuple[float, float, float]] = deque(maxlen=max(1, self.cfg.delay_steps + 1))

    def reset(self, state4: np.ndarray, seed: int | None = None) -> None:
        if seed is not None:
            self.rng = np.random.default_rng(seed)
        self.gyro_bias = float(self.cfg.gyro_bias_init)
        self._buf.clear()
        meas = self._raw_measure(state4, dt=0.005, x_acc=0.0)
        for _ in range(self.cfg.delay_steps + 1):
            self._buf.append(meas)

    def _raw_measure(self, state4: np.ndarray, dt: float, x_acc: float = 0.0) -> Tuple[float, float, float]:
        x, _, theta, theta_dot = state4
        # Random-walk gyro bias
        self.gyro_bias += float(self.rng.normal(0.0, self.cfg.gyro_bias_rw_std * np.sqrt(dt)))

        # Quantized encoder measurement
        rad_per_tick = 2.0 * np.pi / self.cfg.encoder_cpr
        wheel_angle = x / self.cfg.wheel_radius
        ticks = np.round(wheel_angle / rad_per_tick)
        x_meas = float(ticks * rad_per_tick * self.cfg.wheel_radius)

        # Accelerometer pitch angle (slightly corrupted by linear acceleration & white noise)
        accel_disturb = np.clip(-0.015 * x_acc / 9.81, -0.05, 0.05)
        theta_acc = float(theta + accel_disturb + self.rng.normal(0.0, self.cfg.accel_angle_std))

        # Gyro pitch rate measurement (with bias + white noise)
        gyro_meas = float(theta_dot + self.gyro_bias + self.rng.normal(0.0, self.cfg.gyro_noise_std))
        return x_meas, theta_acc, gyro_meas

    def measure(self, state4: np.ndarray, dt: float = 0.005, x_acc: float = 0.0) -> Tuple[float, float, float]:
        raw = self._raw_measure(state4, dt=dt, x_acc=x_acc)
        self._buf.append(raw)
        if self.cfg.delay_steps == 0:
            return raw
        return self._buf[0]


class ComplementaryFilter:
    """Simple 1st-order complementary filter baseline for R5 comparison."""

    def __init__(self, alpha: float = 0.985, dt: float = 0.005):
        self.alpha = alpha
        self.dt = dt
        self.theta = 0.0

    def reset(self, theta0: float = 0.0) -> None:
        self.theta = float(theta0)

    def update(self, theta_acc: float, gyro_rate: float) -> Tuple[float, float]:
        self.theta = self.alpha * (self.theta + gyro_rate * self.dt) + (1.0 - self.alpha) * theta_acc
        return self.theta, gyro_rate


class PitchKalmanFilter:
    """
    2-State Linear Kalman Filter estimating [theta, gyro_bias]^T.
    State transition:
      theta_k = theta_{k-1} + dt * (gyro_meas - bias_{k-1})
      bias_k  = bias_{k-1}
    Measurement:
      z_k = theta_acc
    """

    def __init__(
        self,
        dt: float = 0.005,
        q_angle: float = 1e-4,
        q_bias: float = 3e-5,
        r_measure: float = 3e-3,
        vel_lpf_alpha: float = 0.30,
    ):
        self.dt = dt
        self.q_angle = q_angle
        self.q_bias = q_bias
        self.r_measure = r_measure
        self.vel_lpf_alpha = vel_lpf_alpha
        self.reset()

    def reset(self, x0: float = 0.0, theta0: float = 0.0) -> None:
        self.angle = float(theta0)
        self.bias = 0.0
        self.rate = 0.0
        self.P = np.array([[0.01, 0.0], [0.0, 0.01]], dtype=np.float64)
        self.prev_x = float(x0)
        self.x_dot_filt = 0.0

    def update(self, x_meas: float, theta_acc: float, gyro_meas: float) -> np.ndarray:
        dt = self.dt
        # 1. Predict
        self.rate = gyro_meas - self.bias
        self.angle += dt * self.rate

        P00, P01 = self.P[0, 0], self.P[0, 1]
        P10, P11 = self.P[1, 0], self.P[1, 1]
        self.P[0, 0] = P00 + dt * (dt * P11 - P01 - P10 + self.q_angle)
        self.P[0, 1] = P01 - dt * P11
        self.P[1, 0] = P10 - dt * P11
        self.P[1, 1] = P11 + self.q_bias * dt

        # 2. Update
        S = self.P[0, 0] + self.r_measure
        K0 = self.P[0, 0] / S
        K1 = self.P[1, 0] / S

        y = theta_acc - self.angle
        self.angle += K0 * y
        self.bias += K1 * y

        P00_t, P01_t = self.P[0, 0], self.P[0, 1]
        self.P[0, 0] -= K0 * P00_t
        self.P[0, 1] -= K0 * P01_t
        self.P[1, 0] -= K1 * P00_t
        self.P[1, 1] -= K1 * P01_t

        # 3. Filtered wheel linear velocity
        raw_vel = (x_meas - self.prev_x) / dt
        self.prev_x = x_meas
        self.x_dot_filt = self.vel_lpf_alpha * raw_vel + (1.0 - self.vel_lpf_alpha) * self.x_dot_filt

        return np.array([x_meas, self.x_dot_filt, self.angle, self.rate], dtype=np.float64)
