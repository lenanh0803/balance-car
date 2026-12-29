"""
R4 Model Validation Script:
1. Energy conservation test (damping=0, u=0) -> verifies Lagrangian/Bond Graph equations are error-free.
2. Linearization verification (analytical A, B vs finite-difference Jacobian) + poles, rank(C), rank(O).
3. Cross-verification: 5-state Bond Graph (with L_a) vs 4-state Euler-Lagrange (L_a=0) vs Linearized model.
4. Saves quantitative metrics JSON and publication figure results/figures/fig01_bond_graph_validation.png.
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.linalg import solve_continuous_are

from modeling.twsbr_dynamics import RobotParams, TWSBRDynamics


def test_energy_conservation() -> float:
    """With zero dissipation and zero input, total mechanical energy T + V must be conserved."""
    p = RobotParams.from_yaml()
    p.b_p = 0.0
    p.b_w = 0.0
    p.b_m = 0.0
    p.k_t = 0.0
    p.k_e = 0.0
    dyn = TWSBRDynamics(p)

    s = np.array([0.0, 0.0, np.deg2rad(15.0), 0.0], dtype=np.float64)
    energies = []
    for _ in range(400):
        x, x_dot, th, th_dot = s
        M = dyn.mass_matrix(th)
        v = np.array([x_dot, th_dot])
        T = 0.5 * float(v @ M @ v)
        V = p.m_p * p.g * p.l * np.cos(th)
        energies.append(T + V)
        s, _ = dyn.step_rk4(s, 0.0, dt=0.002, substeps=4)
    energies = np.array(energies)
    return float(np.max(np.abs(energies - energies[0])))


def test_jacobian_match(dyn: TWSBRDynamics) -> Tuple[float, float]:
    """Verify analytical (A, B) against central finite differences of nonlinear 4-state ODE."""
    A_ana, B_ana, _ = dyn.linearize()
    eps = 1e-6
    A_num = np.zeros((4, 4))
    for i in range(4):
        dx = np.zeros(4)
        dx[i] = eps
        f_plus, _ = dyn.euler_lagrange_4state_ode(dx, 0.0)
        f_minus, _ = dyn.euler_lagrange_4state_ode(-dx, 0.0)
        A_num[:, i] = (f_plus - f_minus) / (2.0 * eps)

    f_u_plus, _ = dyn.euler_lagrange_4state_ode(np.zeros(4), eps)
    f_u_minus, _ = dyn.euler_lagrange_4state_ode(np.zeros(4), -eps)
    B_num = ((f_u_plus - f_u_minus) / (2.0 * eps)).reshape(4, 1)

    return float(np.max(np.abs(A_ana - A_num))), float(np.max(np.abs(B_ana - B_num)))


def run_validation() -> None:
    dyn = TWSBRDynamics(RobotParams.from_yaml())
    analysis = dyn.system_analysis()
    A, B = analysis["A"], analysis["B"]

    e_drift = test_energy_conservation()
    err_A, err_B = test_jacobian_match(dyn)

    # Stabilizing LQR gain purely to compare closed-loop trajectories of all 3 models fairly
    Q = np.diag([15.0, 2.0, 80.0, 5.0])
    R = np.array([[0.3]])
    P = solve_continuous_are(A, B, Q, R)
    K = np.linalg.solve(R, B.T @ P)

    dt = dyn.p.dt
    T_sim = 3.0
    N = int(T_sim / dt)
    t = np.arange(N) * dt

    # Initial condition: 12 deg pitch tilt
    x0 = np.array([0.0, 0.0, np.deg2rad(12.0), 0.0], dtype=np.float64)
    s_bg5 = np.array([x0[0], x0[1], x0[2], x0[3], 0.0], dtype=np.float64)
    s_el4 = x0.copy()
    s_lin = x0.copy()

    hist_bg5 = np.zeros((N, 5))
    hist_el4 = np.zeros((N, 4))
    hist_lin = np.zeros((N, 4))
    hist_u = np.zeros(N)
    hist_i_el4 = np.zeros(N)

    for k in range(N):
        hist_bg5[k] = s_bg5
        hist_el4[k] = s_el4
        hist_lin[k] = s_lin

        # External push at t in [1.4, 1.5] s (0.9 N scaled for 0.60 kg mini robot)
        f_ext = 0.9 if (1.4 <= t[k] < 1.5) else 0.0

        # Same feedback law applied independently to each model
        u_bg = float(np.clip(-(K @ s_bg5[:4])[0], -dyn.p.u_max, dyn.p.u_max))
        u_el = float(np.clip(-(K @ s_el4)[0], -dyn.p.u_max, dyn.p.u_max))
        u_ln = float(np.clip(-(K @ s_lin)[0], -dyn.p.u_max, dyn.p.u_max))
        hist_u[k] = u_bg

        s_bg5 = dyn.step_bond_graph_5state_rk4(s_bg5, u_bg, dt=dt, f_ext=f_ext, substeps=20)
        s_el4, i_tot = dyn.step_rk4(s_el4, u_el, dt=dt, f_ext=f_ext, substeps=4)
        hist_i_el4[k] = 0.5 * i_tot  # single motor current for direct comparison with i_a

        # RK4 on linearized continuous model
        _, _, B_d = dyn.linearize()
        def lin_ode(sv):
            return A @ sv + (B[:, 0] * u_ln) + (B_d[:, 0] * f_ext)
        k1 = lin_ode(s_lin)
        k2 = lin_ode(s_lin + 0.5 * dt * k1)
        k3 = lin_ode(s_lin + 0.5 * dt * k2)
        k4 = lin_ode(s_lin + dt * k3)
        s_lin = s_lin + (dt / 6.0) * (k1 + 2 * k2 + 2 * k3 + k4)

    # Discrepancy metrics
    rmse_theta_bg_el = float(np.sqrt(np.mean((np.rad2deg(hist_bg5[:, 2] - hist_el4[:, 2])) ** 2)))
    max_theta_bg_el = float(np.max(np.abs(np.rad2deg(hist_bg5[:, 2] - hist_el4[:, 2]))))
    rmse_x_bg_el = float(np.sqrt(np.mean((hist_bg5[:, 0] - hist_el4[:, 0]) ** 2)))
    rmse_theta_bg_lin = float(np.sqrt(np.mean((np.rad2deg(hist_bg5[:, 2] - hist_lin[:, 2])) ** 2)))
    rmse_i_bg_el = float(np.sqrt(np.mean((hist_bg5[:, 4] - hist_i_el4) ** 2)))

    summary = {
        "energy_conservation_max_drift_J": e_drift,
        "jacobian_max_err_A": err_A,
        "jacobian_max_err_B": err_B,
        "A_matrix": A.tolist(),
        "B_matrix": B.tolist(),
        "open_loop_eigenvalues": [complex(ev).__repr__() for ev in analysis["eigenvalues"]],
        "controllability_rank": analysis["controllability_rank"],
        "observability_rank": analysis["observability_rank"],
        "cross_check_BG5_vs_EL4": {
            "theta_rmse_deg": rmse_theta_bg_el,
            "theta_max_diff_deg": max_theta_bg_el,
            "x_rmse_m": rmse_x_bg_el,
            "current_rmse_A": rmse_i_bg_el,
        },
        "cross_check_BG5_vs_Linear": {
            "theta_rmse_deg": rmse_theta_bg_lin,
        },
    }

    out_json = ROOT / "modeling" / "validation" / "validation_summary.json"
    with open(out_json, "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2)

    # Plot publication-quality validation figure
    fig, axes = plt.subplots(3, 1, figsize=(10, 8.2), sharex=True)

    axes[0].plot(t, np.rad2deg(hist_bg5[:, 2]), label="Bond Graph 5-trạng thái (có $L_a$)", lw=2.2, color="#1d4ed8")
    axes[0].plot(t, np.rad2deg(hist_el4[:, 2]), "--", label="Euler–Lagrange 4-trạng thái ($L_a=0$)", lw=1.8, color="#dc2626")
    axes[0].plot(t, np.rad2deg(hist_lin[:, 2]), ":", label="Mô hình tuyến tính hóa ($\\dot{x}=Ax+Bu$)", lw=1.8, color="#16a34a")
    axes[0].axvspan(1.4, 1.5, color="#f59e0b", alpha=0.18, label="Nhiễu đẩy $F_{ext}=0.9\\,$N")
    axes[0].set_ylabel("Góc nghiêng $\\theta$ [độ]")
    axes[0].set_title(
        f"Kiểm chứng chéo Mô hình R4 (BG5 vs EL4: RMSE $\\theta$ = {rmse_theta_bg_el:.4f}°, "
        f"bảo toàn năng lượng $\\Delta E = {e_drift:.2e}\\,$J)"
    )
    axes[0].grid(True, alpha=0.35)
    axes[0].legend(loc="upper right", fontsize=9)

    axes[1].plot(t, hist_bg5[:, 0], label="Bond Graph 5-trạng thái", lw=2.2, color="#1d4ed8")
    axes[1].plot(t, hist_el4[:, 0], "--", label="Euler–Lagrange 4-trạng thái", lw=1.8, color="#dc2626")
    axes[1].plot(t, hist_lin[:, 0], ":", label="Tuyến tính hóa", lw=1.8, color="#16a34a")
    axes[1].set_ylabel("Vị trí bánh xe $x$ [m]")
    axes[1].grid(True, alpha=0.35)

    axes[2].plot(t, hist_bg5[:, 4], label="Dòng phần ứng $i_a$ (Bond Graph có $L_a$)", lw=2.0, color="#7c3aed")
    axes[2].plot(t, hist_i_el4, "--", label="Dòng tĩnh $i_a$ (Euler–Lagrange $L_a=0$)", lw=1.6, color="#ea580c")
    axes[2].set_ylabel("Dòng 1 động cơ $i_a$ [A]")
    axes[2].set_xlabel("Thời gian $t$ [s]")
    axes[2].grid(True, alpha=0.35)
    axes[2].legend(loc="upper right", fontsize=9)

    plt.tight_layout()
    out_fig = ROOT / "results" / "figures" / "fig01_bond_graph_validation.png"
    plt.savefig(out_fig, dpi=220)
    plt.close()

    print("=== R4 MODEL VALIDATION RESULTS ===")
    print(f"Energy conservation max drift (zero damping): {e_drift:.3e} J")
    print(f"Jacobian verification max error: |dA|={err_A:.3e}, |dB|={err_B:.3e}")
    print(f"Open-loop eigenvalues: {np.round(analysis['eigenvalues'], 4)}")
    print(f"Controllability rank: {analysis['controllability_rank']}/4 | Observability rank: {analysis['observability_rank']}/4")
    print(f"BG5 vs EL4: RMSE_theta={rmse_theta_bg_el:.4f} deg (max={max_theta_bg_el:.4f} deg), RMSE_x={rmse_x_bg_el:.5f} m, RMSE_i={rmse_i_bg_el:.4f} A")
    print(f"BG5 vs Linear: RMSE_theta={rmse_theta_bg_lin:.4f} deg")
    print(f"Saved: {out_fig}")


if __name__ == "__main__":
    run_validation()
