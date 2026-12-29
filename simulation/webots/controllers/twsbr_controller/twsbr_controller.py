"""
Webots Controller for ME6615 Topic 5 TWSBR (runs natively on macOS/Linux/Windows in Webots).
Connects the exact same Kalman Filter + PID / LQR / MPC / SAC RL + Safety Shield to the 3D Webots robot.
Switch controller via environment variable TWSBR_CTRL=pid|lqr|mpc|rl_shield (default: rl_shield).
"""

from __future__ import annotations

import math
import os
import sys
from pathlib import Path

import numpy as np
from controller import Robot  # Provided by Webots Python API

PROJECT_ROOT = Path(__file__).resolve().parents[4]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from ai_rl.env.twsbr_env import TWSBREnv
from modeling.twsbr_dynamics import RobotParams
from simulation.controllers.lqr_controller import LQRController
from simulation.controllers.mpc_controller import LinearMPCController
from simulation.controllers.pid_controller import CascadePIDController
from simulation.controllers.safety_shield import SafetyShield
from simulation.controllers.state_estimator import PitchKalmanFilter


def main():
    robot = Robot()
    timestep = int(robot.getBasicTimeStep())  # 5 ms = 200 Hz
    dt = timestep / 1000.0

    params = RobotParams.from_yaml(PROJECT_ROOT / "config" / "robot_params.yaml")
    params.dt = dt

    left_motor = robot.getDevice("left_wheel_motor")
    right_motor = robot.getDevice("right_wheel_motor")
    left_motor.setPosition(float("inf"))
    right_motor.setPosition(float("inf"))
    left_motor.setVelocity(0.0)
    right_motor.setVelocity(0.0)

    enc_l = robot.getDevice("left_wheel_sensor")
    enc_r = robot.getDevice("right_wheel_sensor")
    imu = robot.getDevice("imu")
    gyro = robot.getDevice("gyro")
    for dev in (enc_l, enc_r, imu, gyro):
        dev.enable(timestep)

    ctrl_mode = os.environ.get("TWSBR_CTRL", "rl_shield").lower()
    kf = PitchKalmanFilter(dt=dt)
    shield = SafetyShield(params)
    pid = CascadePIDController()
    lqr = LQRController(params)
    mpc = LinearMPCController(params)

    rl_model = None
    if ctrl_mode in ("rl_raw", "rl_shield"):
        rl_algo = os.environ.get("TWSBR_RL_ALGO", "ppo").lower()
        if rl_algo == "sac":
            from stable_baselines3 import SAC
            rl_model = SAC.load(str(PROJECT_ROOT / "ai_rl" / "weights" / "best_sac.zip"), device="cpu")
        else:
            from stable_baselines3 import PPO
            rl_model = PPO.load(str(PROJECT_ROOT / "ai_rl" / "weights" / "best_ppo.zip"), device="cpu")

    u_prev = 0.0
    initialized = False
    print(f"[Webots TWSBR] Running controller mode: {ctrl_mode} @ {1.0/dt:.0f} Hz")

    while robot.step(timestep) != -1:
        el, er = enc_l.getValue(), enc_r.getValue()
        pitch_acc = imu.getRollPitchYaw()[1]
        gyro_y = gyro.getValues()[1]
        if any(math.isnan(v) for v in (el, er, pitch_acc, gyro_y)):
            continue
        x_meas = 0.5 * (el + er) * params.r
        if not initialized:
            kf.reset(x0=x_meas, theta0=pitch_acc)
            initialized = True
        s_hat = kf.update(x_meas, pitch_acc, gyro_y)

        if ctrl_mode == "pid":
            u_raw = pid.compute(s_hat, x_ref=0.0, v_ref=0.0)
        elif ctrl_mode == "lqr":
            u_raw = lqr.compute(s_hat, x_ref=0.0, v_ref=0.0)
        elif ctrl_mode == "mpc":
            u_raw = mpc.compute(s_hat, x_ref=0.0, v_ref=0.0)
        else:
            obs = TWSBREnv.build_obs(s_hat, 0.0, 0.0, u_prev, params.u_max)
            act, _ = rl_model.predict(obs, deterministic=True)
            u_raw = float(act[0]) * params.u_max

        if ctrl_mode == "rl_raw":
            u_safe = float(np.clip(u_raw, -params.u_max, params.u_max))
        else:
            u_safe, _ = shield.filter_action(u_raw, s_hat, 0.0, 0.0)

        u_prev = u_safe
        omega_rel = (s_hat[1] / params.r) - s_hat[3]
        tau_wheel = 0.5 * (params.alpha * u_safe - params.beta * omega_rel)
        left_motor.setTorque(float(tau_wheel))
        right_motor.setTorque(float(tau_wheel))


if __name__ == "__main__":
    main()
