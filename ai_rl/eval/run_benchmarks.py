"""
R8 Comprehensive Closed-Loop SIL Benchmark Suite (Held-Out Test Set T1-T5, test_seed=9999).
Compares 5 controllers fairly on identical nonlinear 5-state Bond Graph plant + noisy sensors + Kalman Filter:
  1. Cascade_PID (Baseline with anti-windup)
  2. LQR         (Nominal discrete-time LQR)
  3. Linear_MPC  (Constrained receding-horizon MPC)
  4. SAC_Raw     (Trained RL SAC without Safety Shield - ablation)
  5. SAC_Shield  (Trained RL SAC + Independent 3-level Safety Shield)

Test Scenarios (Strictly Held-Out, including Out-of-Distribution stress tests):
  - T1_Tilt15:       Initial pitch tilt 15 deg, nominal load
  - T2_Push1.2N:     Horizontal impulse disturbance 1.2 N for 0.10 s (OOD push > 0.9 N train max)
  - T3_Payload50:    +50% top-deck payload (+0.250 kg at z=0.16 m -> OOD mass & CoM!) + 12 deg tilt + 0.8 N push
  - T4_Track1m:      Smooth position ramp tracking 0 -> 0.8 m -> 0 m (v_max = 0.35 m/s)
  - T5_HeavyNoise:   2x IMU noise + 15 ms latency (3 steps) + 0.35 V motor deadzone + 10 deg tilt + 0.8 N push
"""

from __future__ import annotations

import json
import sys
import time
from pathlib import Path
from typing import Callable, Dict, List, Tuple

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from stable_baselines3 import PPO, SAC

from ai_rl.env.twsbr_env import TWSBREnv
from modeling.twsbr_dynamics import RobotParams, TWSBRDynamics
from simulation.controllers.lqr_controller import LQRController
from simulation.controllers.mpc_controller import LinearMPCController
from simulation.controllers.pid_controller import CascadePIDController
from simulation.controllers.safety_shield import SafetyShield
from simulation.controllers.state_estimator import (
    PitchKalmanFilter,
    SensorNoiseConfig,
    SensorSuite,
)


def _trapezoid_track_1m(t: float) -> Tuple[float, float]:
    """High-level trajectory planner (R6): smooth position ramp 0 -> 0.8 m -> 0 m (v_max = 0.35 m/s)."""
    v = 0.35
    dist = 0.8
    t_ramp = dist / v  # 2.286 s
    if t < 0.8:
        return 0.0, 0.0
    elif t < 0.8 + t_ramp:
        return v * (t - 0.8), 0.0
    elif t < 4.5:
        return dist, 0.0
    elif t < 4.5 + t_ramp:
        return dist - v * (t - 4.5), 0.0
    return 0.0, 0.0


def make_test_scenarios() -> List[Dict]:
    return [
        {
            "id": "T1_Tilt15",
            "label": "T1: Góc lệch ban đầu 15°",
            "duration_s": 5.0,
            "theta0_deg": 15.0,
            "extra_payload_kg": 0.0,
            "deadzone_v": 0.15,
            "noise_scale": 1.0,
            "delay_steps": 1,
            "push_fn": lambda t: 0.0,
            "ref_fn": lambda t: (0.0, 0.0),
        },
        {
            "id": "T2_Push1.2N",
            "label": "T2: Xung lực đẩy ngang 1.2 N (OOD)",
            "duration_s": 5.0,
            "theta0_deg": 2.0,
            "extra_payload_kg": 0.0,
            "deadzone_v": 0.15,
            "noise_scale": 1.0,
            "delay_steps": 1,
            "push_fn": lambda t: 1.2 if (1.2 <= t < 1.3) else (-1.1 if (3.0 <= t < 3.1) else 0.0),
            "ref_fn": lambda t: (0.0, 0.0),
        },
        {
            "id": "T3_Payload50",
            "label": "T3: Tăng tải +50% (+0.250 kg OOD) + Đẩy 0.8 N",
            "duration_s": 6.0,
            "theta0_deg": 12.0,
            "extra_payload_kg": 0.250,
            "deadzone_v": 0.20,
            "noise_scale": 1.0,
            "delay_steps": 1,
            "push_fn": lambda t: 0.8 if (2.5 <= t < 2.6) else 0.0,
            "ref_fn": lambda t: (0.0, 0.0),
        },
        {
            "id": "T4_Track1m",
            "label": "T4: Bám quỹ đạo hình thang 0 → 1.0 m → 0 m (v=0.45 m/s)",
            "duration_s": 8.0,
            "theta0_deg": 0.0,
            "extra_payload_kg": 0.0,
            "deadzone_v": 0.15,
            "noise_scale": 1.0,
            "delay_steps": 1,
            "push_fn": lambda t: 0.0,
            "ref_fn": _trapezoid_track_1m,
        },
        {
            "id": "T5_HeavyNoise",
            "label": "T5: Nhiễu IMU ×2 + Trễ 15 ms + Deadzone 0.35 V",
            "duration_s": 5.0,
            "theta0_deg": 10.0,
            "extra_payload_kg": 0.125,
            "deadzone_v": 0.35,
            "noise_scale": 2.0,
            "delay_steps": 3,
            "push_fn": lambda t: 0.8 if (2.0 <= t < 2.1) else 0.0,
            "ref_fn": lambda t: (0.0, 0.0),
        },
    ]


def compute_settling_time(t: np.ndarray, theta_deg: np.ndarray, band_deg: float = 1.5) -> float:
    outside = np.where(np.abs(theta_deg) > band_deg)[0]
    if len(outside) == 0:
        return 0.0
    last_idx = int(outside[-1])
    if last_idx >= len(t) - 1:
        return float(t[-1])
    return float(t[last_idx + 1])


def simulate_single(
    ctrl_name: str,
    scenario: Dict,
    base_params: RobotParams,
    sac_model: SAC,
    ppo_model: PPO,
    seed: int = 9999,
) -> Tuple[Dict, pd.DataFrame]:
    # Build physical plant for this test scenario (using full 5-state Bond Graph plant!)
    plant_params = base_params.with_payload(scenario["extra_payload_kg"], mount_height=0.160)
    plant_params.pwm_deadzone_v = scenario["deadzone_v"]
    dyn = TWSBRDynamics(plant_params)

    # Controllers ALWAYS use nominal base_params (they do NOT know the OOD payload!)
    pid = CascadePIDController()
    lqr = LQRController(base_params)
    mpc = LinearMPCController(base_params)
    shield = SafetyShield(base_params)

    s_cfg = SensorNoiseConfig(
        accel_angle_std=0.0035 * scenario["noise_scale"],
        gyro_noise_std=0.0050 * scenario["noise_scale"],
        gyro_bias_init=0.020 * scenario["noise_scale"],
        delay_steps=scenario["delay_steps"],
    )
    sensors = SensorSuite(s_cfg, seed=seed)
    kf = PitchKalmanFilter(dt=base_params.dt)

    dt = base_params.dt
    N = int(scenario["duration_s"] / dt)
    state5 = np.array([0.0, 0.0, np.deg2rad(scenario["theta0_deg"]), 0.0, 0.0], dtype=np.float64)
    sensors.reset(state5[:4], seed=seed)
    kf.reset(x0=state5[0], theta0=state5[2])

    u_prev = 0.0
    prev_xdot = 0.0
    survived = True
    energy_J = 0.0
    comp_times_ms = []
    rows = []

    for k in range(N):
        t_now = k * dt
        x_ref, v_ref = scenario["ref_fn"](t_now)
        f_ext = scenario["push_fn"](t_now)

        x_acc = (state5[1] - prev_xdot) / dt
        prev_xdot = state5[1]
        x_m, th_acc, gyro_m = sensors.measure(state5[:4], dt=dt, x_acc=x_acc)
        s_hat = kf.update(x_m, th_acc, gyro_m)

        t_c0 = time.perf_counter()
        if ctrl_name == "Cascade_PID":
            u_raw = pid.compute(s_hat, x_ref=x_ref, v_ref=v_ref)
            u_cmd, s_info = u_raw, {"level": 0}
        elif ctrl_name == "LQR":
            u_raw = lqr.compute(s_hat, x_ref=x_ref, v_ref=v_ref)
            u_cmd, s_info = u_raw, {"level": 0}
        elif ctrl_name == "Linear_MPC":
            u_raw = mpc.compute(s_hat, x_ref=x_ref, v_ref=v_ref)
            u_cmd, s_info = u_raw, {"level": 0}
        elif ctrl_name == "SAC_Raw":
            obs = TWSBREnv.build_obs(s_hat, x_ref, v_ref, u_prev, base_params.u_max)
            act, _ = sac_model.predict(obs, deterministic=True)
            u_raw = float(act[0]) * base_params.u_max
            u_cmd, s_info = u_raw, {"level": 0}
        elif ctrl_name == "SAC_Shield":
            obs = TWSBREnv.build_obs(s_hat, x_ref, v_ref, u_prev, base_params.u_max)
            act, _ = sac_model.predict(obs, deterministic=True)
            u_raw = float(act[0]) * base_params.u_max
            u_cmd, s_info = shield.filter_action(u_raw, s_hat, x_ref=x_ref, v_ref=v_ref)
        elif ctrl_name == "PPO_Raw":
            obs = TWSBREnv.build_obs(s_hat, x_ref, v_ref, u_prev, base_params.u_max)
            act, _ = ppo_model.predict(obs, deterministic=True)
            u_raw = float(act[0]) * base_params.u_max
            u_cmd, s_info = u_raw, {"level": 0}
        elif ctrl_name == "PPO_Shield":
            obs = TWSBREnv.build_obs(s_hat, x_ref, v_ref, u_prev, base_params.u_max)
            act, _ = ppo_model.predict(obs, deterministic=True)
            u_raw = float(act[0]) * base_params.u_max
            u_cmd, s_info = shield.filter_action(u_raw, s_hat, x_ref=x_ref, v_ref=v_ref)
        else:
            raise ValueError(ctrl_name)
        comp_times_ms.append((time.perf_counter() - t_c0) * 1000.0)

        # Integrate FULL 5-state Bond Graph plant!
        state5 = dyn.step_bond_graph_5state_rk4(state5, u_cmd, dt=dt, f_ext=f_ext, substeps=10)
        u_prev = u_cmd

        # Instantaneous electrical power of 2 motors: P = |2 * u * i_a|
        power_w = abs(2.0 * u_cmd * state5[4])
        energy_J += power_w * dt

        rows.append(
            {
                "t": t_now,
                "x": state5[0],
                "x_ref": x_ref,
                "x_dot": state5[1],
                "theta_deg": np.rad2deg(state5[2]),
                "theta_dot_dps": np.rad2deg(state5[3]),
                "i_a": state5[4],
                "u_raw": u_raw,
                "u_cmd": u_cmd,
                "shield_level": s_info["level"],
            }
        )

        if abs(state5[2]) > np.deg2rad(45.0):
            survived = False
            break

    df = pd.DataFrame(rows)
    th = df["theta_deg"].to_numpy()
    t_arr = df["t"].to_numpy()
    rmse_theta = float(np.sqrt(np.mean(th ** 2)))
    iae_theta = float(np.sum(np.abs(th)) * dt)
    max_theta = float(np.max(np.abs(th)))
    rmse_x = float(np.sqrt(np.mean((df["x"] - df["x_ref"]) ** 2)))
    ts_s = compute_settling_time(t_arr, th) if survived else scenario["duration_s"]
    du_rms = float(np.sqrt(np.mean(np.diff(df["u_cmd"].to_numpy(), prepend=0.0) ** 2)))

    metrics = {
        "scenario": scenario["id"],
        "controller": ctrl_name,
        "survived": survived,
        "survival_time_s": float(t_arr[-1]) if len(t_arr) else 0.0,
        "rmse_theta_deg": round(rmse_theta, 3),
        "iae_theta_deg_s": round(iae_theta, 3),
        "max_theta_deg": round(max_theta, 2),
        "rmse_x_m": round(rmse_x, 4),
        "settling_time_s": round(ts_s, 3),
        "energy_J": round(energy_J, 2),
        "du_rms_V": round(du_rms, 3),
        "shield_l2_pct": round(100.0 * shield.intervention_rate, 2) if "Shield" in ctrl_name else 0.0,
        "avg_step_ms": round(float(np.mean(comp_times_ms)), 3),
    }
    return metrics, df


def run_all_benchmarks() -> None:
    base_params = RobotParams.from_yaml()
    sac_path = ROOT / "ai_rl" / "weights" / "best_sac.zip"
    ppo_path = ROOT / "ai_rl" / "weights" / "best_ppo.zip"
    sac_model = SAC.load(str(sac_path), device="cpu")
    ppo_model = PPO.load(str(ppo_path), device="cpu")

    scenarios = make_test_scenarios()
    controllers = ["Cascade_PID", "LQR", "Linear_MPC", "SAC_Raw", "SAC_Shield", "PPO_Raw", "PPO_Shield"]

    all_metrics: List[Dict] = []
    trajs: Dict[Tuple[str, str], pd.DataFrame] = {}

    log_dir = ROOT / "results" / "sim_logs"
    log_dir.mkdir(parents=True, exist_ok=True)

    for sc in scenarios:
        for ctrl in controllers:
            m, df = simulate_single(ctrl, sc, base_params, sac_model, ppo_model, seed=9999)
            all_metrics.append(m)
            trajs[(sc["id"], ctrl)] = df
            df.to_csv(log_dir / f"{sc['id']}_{ctrl}.csv", index=False)

    res_df = pd.DataFrame(all_metrics)
    res_df.to_csv(log_dir / "benchmark_summary.csv", index=False)

    print("\n=== R8 BENCHMARK SUMMARY (HELD-OUT TEST SET T1-T5, 5-STATE BOND GRAPH PLANT) ===")
    print(res_df.to_string(index=False))

    # --- Figure 4: Time-domain comparison on T2 (Push OOD) & T3 (+50% Payload OOD) ---
    style = {
        "Cascade_PID": ("#64748b", "--", 1.6),
        "LQR": ("#d97706", "-.", 1.8),
        "Linear_MPC": ("#059669", ":", 1.9),
        "SAC_Shield": ("#7c3aed", "-", 1.9),
        "PPO_Shield": ("#2563eb", "-", 2.3),
    }
    fig, axes = plt.subplots(2, 2, figsize=(12.5, 7.6), sharex="col")
    for col, sc_id, title in [
        (0, "T2_Push1.2N", "T2: Nhiễu xung lực ngang 1.2 N / -1.1 N (OOD)"),
        (1, "T3_Payload50", "T3: Tăng tải +50% (+0.250 kg OOD) + Đẩy 0.8 N"),
    ]:
        for ctrl, (c, ls, lw) in style.items():
            df = trajs[(sc_id, ctrl)]
            axes[0, col].plot(df["t"], df["theta_deg"], color=c, ls=ls, lw=lw, label=ctrl)
            axes[1, col].plot(df["t"], df["u_cmd"], color=c, ls=ls, lw=lw, label=ctrl)
        axes[0, col].axhline(18, color="#dc2626", ls="--", lw=0.9, alpha=0.5, label="Ngưỡng cảnh báo Shield (±18°)" if col == 0 else None)
        axes[0, col].axhline(-18, color="#dc2626", ls="--", lw=0.9, alpha=0.5)
        axes[0, col].set_title(title)
        axes[0, col].set_ylabel("Góc nghiêng $\\theta$ [độ]")
        axes[0, col].grid(True, alpha=0.35)
        axes[1, col].set_ylabel("Điện áp điều khiển $u$ [V]")
        axes[1, col].set_xlabel("Thời gian $t$ [s]")
        axes[1, col].grid(True, alpha=0.35)
    axes[0, 0].legend(loc="upper right", fontsize=8.5)
    plt.tight_layout()
    fig4 = ROOT / "results" / "figures" / "fig04_benchmark_responses.png"
    plt.savefig(fig4, dpi=220)
    plt.close()

    # --- Figure 5: Tracking T4 + Quantitative Bar Chart across T1-T5 ---
    fig, axes = plt.subplots(1, 2, figsize=(12.5, 4.8))
    df_ref = trajs[("T4_Track1m", "SAC_Shield")]
    axes[0].plot(df_ref["t"], df_ref["x_ref"], "k--", lw=1.6, label="Quỹ đạo đặt $x_{\\text{ref}}$")
    for ctrl, (c, ls, lw) in style.items():
        df = trajs[("T4_Track1m", ctrl)]
        axes[0].plot(df["t"], df["x"], color=c, ls=ls, lw=lw, label=ctrl)
    axes[0].set_title("T4: Đáp ứng bám quỹ đạo vị trí 0 → 0.8 m → 0 m")
    axes[0].set_xlabel("Thời gian $t$ [s]")
    axes[0].set_ylabel("Vị trí $x$ [m]")
    axes[0].set_ylim(-0.22, 1.18)
    axes[0].grid(True, alpha=0.35)
    axes[0].legend(loc="upper left", fontsize=8.5, framealpha=0.92)

    # Bar chart of RMSE theta across T1, T2, T3, T5
    sc_ids = ["T1_Tilt15", "T2_Push1.2N", "T3_Payload50", "T5_HeavyNoise"]
    x_pos = np.arange(len(sc_ids))
    bar_w = 0.16
    ctrl_bars = ["Cascade_PID", "LQR", "Linear_MPC", "SAC_Shield", "PPO_Shield"]
    for idx, ctrl in enumerate(ctrl_bars):
        vals = [
            float(res_df[(res_df["scenario"] == s) & (res_df["controller"] == ctrl)]["rmse_theta_deg"].iloc[0])
            for s in sc_ids
        ]
        c = style[ctrl][0]
        axes[1].bar(x_pos + (idx - 2.0) * bar_w, vals, width=bar_w, color=c, label=ctrl)
    axes[1].set_xticks(x_pos)
    axes[1].set_xticklabels(["T1\n(15°)", "T2\n(Push 1.2N)", "T3\n(+50% Load)", "T5\n(Noise×2)"])
    axes[1].set_ylabel("RMSE Góc nghiêng $\\theta$ [độ] (thấp hơn = tốt hơn)")
    axes[1].set_title("So sánh Định lượng RMSE Góc nghiêng trên Tập Test")
    axes[1].set_ylim(0.0, 3.35)
    axes[1].grid(True, axis="y", alpha=0.35)
    axes[1].legend(loc="upper center", ncol=3, fontsize=8.0, framealpha=0.92)

    plt.tight_layout()
    fig5 = ROOT / "results" / "figures" / "fig05_tracking_and_metrics.png"
    plt.savefig(fig5, dpi=220)
    plt.close()
    print(f"\nSaved figures: {fig4} and {fig5}")


if __name__ == "__main__":
    run_all_benchmarks()
