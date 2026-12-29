"""
Verification Script for R5 (Sensor Suite + Kalman Filter vs Complementary Filter)
and R6 (Cascade PID with Anti-Windup, LQR, and Constrained Linear MPC).
Generates results/figures/fig02_sensor_kalman_filter.png and prints closed-loop sanity checks.
"""

from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from modeling.twsbr_dynamics import RobotParams, TWSBRDynamics
from simulation.controllers.lqr_controller import LQRController
from simulation.controllers.mpc_controller import LinearMPCController
from simulation.controllers.pid_controller import CascadePIDController
from simulation.controllers.state_estimator import (
    ComplementaryFilter,
    PitchKalmanFilter,
    SensorNoiseConfig,
    SensorSuite,
)


def verify_kalman_filter() -> None:
    params = RobotParams.from_yaml()
    dyn = TWSBRDynamics(params)
    lqr = LQRController(params)
    sensors = SensorSuite(SensorNoiseConfig(gyro_bias_init=0.035), seed=42)
    kf = PitchKalmanFilter(dt=params.dt)
    cf = ComplementaryFilter(alpha=0.985, dt=params.dt)

    s = np.array([0.0, 0.0, np.deg2rad(10.0), 0.0], dtype=np.float64)
    sensors.reset(s, seed=42)
    kf.reset(x0=s[0], theta0=s[2])
    cf.reset(theta0=s[2])

    N = 1000  # 5 seconds at 200 Hz
    t = np.arange(N) * params.dt
    true_th = np.zeros(N)
    acc_th = np.zeros(N)
    cf_th = np.zeros(N)
    kf_th = np.zeros(N)
    true_bias = np.zeros(N)
    kf_bias = np.zeros(N)

    prev_xdot = 0.0
    for k in range(N):
        x_acc = (s[1] - prev_xdot) / params.dt
        prev_xdot = s[1]
        x_m, th_acc, gyro_m = sensors.measure(s, dt=params.dt, x_acc=x_acc)
        s_hat = kf.update(x_m, th_acc, gyro_m)
        th_cf, _ = cf.update(th_acc, gyro_m)

        true_th[k] = np.rad2deg(s[2])
        acc_th[k] = np.rad2deg(th_acc)
        cf_th[k] = np.rad2deg(th_cf)
        kf_th[k] = np.rad2deg(s_hat[2])
        true_bias[k] = np.rad2deg(sensors.gyro_bias)
        kf_bias[k] = np.rad2deg(kf.bias)

        f_ext = 0.9 if (2.0 <= t[k] < 2.1) else 0.0
        u = lqr.compute(s_hat, x_ref=0.0, v_ref=0.0)
        s, _ = dyn.step_rk4(s, u, dt=params.dt, f_ext=f_ext)

    rmse_acc = float(np.sqrt(np.mean((acc_th - true_th) ** 2)))
    rmse_cf = float(np.sqrt(np.mean((cf_th - true_th) ** 2)))
    rmse_kf = float(np.sqrt(np.mean((kf_th - true_th) ** 2)))

    fig, axes = plt.subplots(2, 1, figsize=(10, 6.2), sharex=True)
    axes[0].plot(t, acc_th, color="#94a3b8", alpha=0.55, lw=1.0, label=f"Gia tốc kế thô (RMSE={rmse_acc:.3f}°)")
    axes[0].plot(t, cf_th, "--", color="#f59e0b", lw=1.6, label=f"Complementary Filter (RMSE={rmse_cf:.3f}°)")
    axes[0].plot(t, kf_th, color="#2563eb", lw=1.9, label=f"Kalman Filter 2-trạng thái (RMSE={rmse_kf:.3f}°)")
    axes[0].plot(t, true_th, ":", color="#0f172a", lw=1.5, label="Góc thực (Ground Truth)")
    axes[0].set_ylabel("Góc nghiêng $\\theta$ [độ]")
    axes[0].set_title("Kiểm chứng R5: So sánh Ước lượng Góc nghiêng (Kalman Filter vs Complementary Filter)")
    axes[0].grid(True, alpha=0.35)
    axes[0].legend(loc="upper right", fontsize=9)

    axes[1].plot(t, true_bias, "--", color="#0f172a", lw=1.8, label="Độ trôi Gyro thực $b_{\\text{gyro}}$")
    axes[1].plot(t, kf_bias, color="#dc2626", lw=2.0, label="Độ trôi ước lượng $\\hat{b}_{\\text{gyro}}$ (Kalman)")
    axes[1].set_ylabel("Gyro Bias [độ/s]")
    axes[1].set_xlabel("Thời gian $t$ [s]")
    axes[1].grid(True, alpha=0.35)
    axes[1].legend(loc="lower right", fontsize=9)

    plt.tight_layout()
    out_fig = ROOT / "results" / "figures" / "fig02_sensor_kalman_filter.png"
    plt.savefig(out_fig, dpi=220)
    plt.close()
    print(f"[R5] RMSE_acc={rmse_acc:.3f} deg | RMSE_CF={rmse_cf:.3f} deg | RMSE_KF={rmse_kf:.3f} deg -> {out_fig}")


def verify_classical_controllers() -> None:
    params = RobotParams.from_yaml()
    dyn = TWSBRDynamics(params)
    controllers = {
        "Cascade_PID": CascadePIDController(),
        "LQR": LQRController(params),
        "Linear_MPC": LinearMPCController(params),
    }

    print("[R6] Sanity check on theta0=10 deg + push 0.9N at t=2s (Mini 0.60 kg):")
    for name, ctrl in controllers.items():
        ctrl.reset()
        s = np.array([0.0, 0.0, np.deg2rad(10.0), 0.0], dtype=np.float64)
        sensors = SensorSuite(SensorNoiseConfig(), seed=42)
        sensors.reset(s, seed=42)
        kf = PitchKalmanFilter(dt=params.dt)
        kf.reset(x0=s[0], theta0=s[2])

        survived = True
        thetas = []
        for k in range(1000):
            t_now = k * params.dt
            x_m, th_acc, gyro_m = sensors.measure(s, dt=params.dt)
            s_hat = kf.update(x_m, th_acc, gyro_m)
            u = ctrl.compute(s_hat, x_ref=0.0, v_ref=0.0)
            f_ext = 0.9 if (2.0 <= t_now < 2.1) else 0.0
            s, _ = dyn.step_rk4(s, u, dt=params.dt, f_ext=f_ext)
            thetas.append(np.rad2deg(s[2]))
            if abs(s[2]) > np.deg2rad(45.0):
                survived = False
                break
        rmse = float(np.sqrt(np.mean(np.square(thetas))))
        max_th = float(np.max(np.abs(thetas)))
        print(f"  - {name:12s}: survived={survived}, RMSE_theta={rmse:.3f} deg, max|theta|={max_th:.2f} deg, final_x={s[0]:.3f} m")


if __name__ == "__main__":
    verify_kalman_filter()
    verify_classical_controllers()
