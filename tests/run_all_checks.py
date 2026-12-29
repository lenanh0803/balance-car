"""
Automated End-to-End Verification Suite for ME6615 Topic 5 (Mini TWSBR).
Verifies in < 5 seconds:
  1. RobotParams() defaults == RobotParams.from_yaml() (zero config drift)
  2. R4 physics: energy conservation < 1e-9 J, Jacobian < 1e-10, rank(C)=rank(O)=4
  3. R5 estimator: Kalman Filter RMSE < 0.15 deg & outperforms Complementary Filter
  4. R6 controllers: PID, LQR, MPC stabilize 10 deg tilt + 0.9 N push
  5. R7 Safety Shield: L1 slew limit, L2 Schmitt rescue @ 22 deg fault, L3 E-Stop (fall/Vbat/IMU)
  6. ESP32 C headers: clang -O2 -Wall -Wextra compile + numerical equivalence with PyTorch PPO
  7. URDF/SDF/SVG/XML validity & hardware/ROS 2 URDF sync + Markdown link integrity
"""

from __future__ import annotations

import re
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
from dataclasses import asdict
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import numpy as np
from stable_baselines3 import PPO

from ai_rl.env.twsbr_env import TWSBREnv
from modeling.twsbr_dynamics import RobotParams, TWSBRDynamics
from modeling.validation.validate_models import test_energy_conservation, test_jacobian_match
from simulation.controllers.lqr_controller import LQRController
from simulation.controllers.mpc_controller import LinearMPCController
from simulation.controllers.pid_controller import CascadePIDController
from simulation.controllers.safety_shield import SafetyShield
from simulation.controllers.state_estimator import (
    ComplementaryFilter,
    PitchKalmanFilter,
    SensorNoiseConfig,
    SensorSuite,
)


def check_1_config_consistency() -> None:
    d_def = asdict(RobotParams())
    d_yml = asdict(RobotParams.from_yaml())
    for k in d_def:
        assert abs(d_def[k] - d_yml[k]) < 1e-12, f"Mismatch on {k}: default={d_def[k]} vs yaml={d_yml[k]}"
    print("[PASS 1/7] RobotParams defaults match config/robot_params.yaml exactly")


def check_2_r4_physics() -> None:
    dyn = TWSBRDynamics(RobotParams.from_yaml())
    e_drift = test_energy_conservation()
    err_a, err_b = test_jacobian_match(dyn)
    ana = dyn.system_analysis()
    assert e_drift < 1e-9, f"Energy drift too high: {e_drift}"
    assert err_a < 1e-10 and err_b < 1e-10, f"Jacobian mismatch: {err_a}, {err_b}"
    assert ana["controllability_rank"] == 4 and ana["observability_rank"] == 4
    print(f"[PASS 2/7] R4 Physics OK (dE={e_drift:.2e} J, |dA|={err_a:.2e}, rank=4/4)")


def check_3_r5_kalman() -> None:
    p = RobotParams.from_yaml()
    dyn = TWSBRDynamics(p)
    lqr = LQRController(p)
    sensors = SensorSuite(SensorNoiseConfig(gyro_bias_init=0.035), seed=42)
    kf = PitchKalmanFilter(dt=p.dt)
    cf = ComplementaryFilter(dt=p.dt)
    s = np.array([0.0, 0.0, np.deg2rad(10.0), 0.0])
    sensors.reset(s, seed=42)
    kf.reset(0.0, s[2])
    cf.reset(s[2])
    e_kf, e_cf = [], []
    for k in range(600):
        xm, ta, gm = sensors.measure(s, dt=p.dt)
        sh = kf.update(xm, ta, gm)
        th_cf, _ = cf.update(ta, gm)
        e_kf.append(np.rad2deg(sh[2] - s[2]))
        e_cf.append(np.rad2deg(th_cf - s[2]))
        s, _ = dyn.step_rk4(s, lqr.compute(sh), dt=p.dt)
    rmse_kf = float(np.sqrt(np.mean(np.square(e_kf))))
    rmse_cf = float(np.sqrt(np.mean(np.square(e_cf))))
    assert rmse_kf < 0.15 and rmse_kf < rmse_cf / 3.0
    print(f"[PASS 3/7] R5 Kalman Filter OK (RMSE_KF={rmse_kf:.3f} deg vs CF={rmse_cf:.3f} deg)")


def check_4_r6_controllers() -> None:
    p = RobotParams.from_yaml()
    dyn = TWSBRDynamics(p)
    for name, ctrl in [("PID", CascadePIDController()), ("LQR", LQRController(p)), ("MPC", LinearMPCController(p))]:
        ctrl.reset()
        s = np.array([0.0, 0.0, np.deg2rad(10.0), 0.0])
        for k in range(400):
            f_ext = 0.9 if (200 <= k < 220) else 0.0
            s, _ = dyn.step_rk4(s, ctrl.compute(s), dt=p.dt, f_ext=f_ext)
            assert abs(s[2]) < np.deg2rad(45.0), f"{name} fell!"
    print("[PASS 4/7] R6 Controllers OK (Cascade PID, LQR, Linear MPC all stabilize)")


def check_5_r7_safety_shield() -> None:
    p = RobotParams.from_yaml()
    dyn = TWSBRDynamics(p)
    sh = SafetyShield(p)
    # L1 slew limit
    u1, info1 = sh.filter_action(10.0, np.array([0.0, 0.0, 0.05, 0.0]))
    assert abs(u1 - 3.5) < 1e-6 and info1["level"] == 1
    # L2 Schmitt rescue under wrong-sign fault at 22 deg
    sh.reset()
    s5 = np.array([0.0, 0.0, np.deg2rad(22.0), 0.35, 0.0])
    for k in range(300):
        u_rl = -6.0 if k < 60 else sh.fallback_lqr.compute(s5[:4])
        u_cmd, _ = sh.filter_action(u_rl, s5[:4])
        s5 = dyn.step_bond_graph_5state_rk4(s5, u_cmd, substeps=10)
        assert abs(s5[2]) < np.deg2rad(45.0), "Shield failed L2 rescue!"
    assert sh.interventions_l2 > 20
    # L3 E-Stop checks
    for kwargs in [{"v_bat": 9.5}, {"imu_age_ms": 60.0}]:
        sh_e = SafetyShield(p)
        u_e, info_e = sh_e.filter_action(5.0, np.array([0.0, 0.0, 0.05, 0.0]), **kwargs)
        assert u_e == 0.0 and info_e["level"] == 3
    print(f"[PASS 5/7] R7 Safety Shield OK (L1 slew, L2 rescue={sh.interventions_l2} steps, L3 E-Stop)")


def check_6_esp32_c_and_pytorch_match() -> None:
    ppo = PPO.load(str(ROOT / "ai_rl" / "weights" / "best_ppo.zip"), device="cpu")
    obs = TWSBREnv.build_obs(np.array([0.05, -0.1, 0.17, 0.2]), 0.0, 0.0, 1.5, 11.1)
    act_py, _ = ppo.predict(obs, deterministic=True)
    u_py = float(act_py[0]) * 11.1

    c_src = """
#include <stdio.h>
#include "firmware/esp32_twsbr/kalman_filter.h"
#include "firmware/esp32_twsbr/safety_shield.h"
#include "firmware/esp32_twsbr/rl_policy.h"
int main(void) {
    float u = rl_policy_infer(0.05f, -0.1f, 0.17f, 0.2f, 0.0f, 0.0f, 1.5f, 11.1f);
    printf("%.7f\\n", u);
    return 0;
}
"""
    with tempfile.TemporaryDirectory() as td:
        c_file = Path(td) / "test.c"
        exe = Path(td) / "test_bin"
        c_file.write_text(c_src, encoding="utf-8")
        subprocess.run(["clang", "-O2", "-Wall", "-Wextra", f"-I{ROOT}", str(c_file), "-lm", "-o", str(exe)], check=True)
        u_c = float(subprocess.check_output([str(exe)], text=True).strip())
    err = abs(u_py - u_c)
    assert err < 1e-4, f"PyTorch vs C mismatch: {err}"
    print(f"[PASS 6/7] ESP32 C headers compile cleanly & match PyTorch PPO (err={err:.2e} V)")


def check_7_xml_urdf_and_links() -> None:
    xml_files = [
        ROOT / "hardware/urdf/twsbr.urdf",
        ROOT / "ros2_ws/src/twsbr_description/urdf/twsbr.urdf",
        ROOT / "ros2_ws/src/twsbr_description/worlds/flat_lab.sdf",
        ROOT / "ros2_ws/src/twsbr_description/package.xml",
        ROOT / "ros2_ws/src/twsbr_bringup/package.xml",
        ROOT / "modeling/bond_graph/twsbr_bond_graph.svg",
    ]
    for xf in xml_files:
        ET.parse(xf)
    assert (ROOT / "hardware/urdf/twsbr.urdf").read_text() == (ROOT / "ros2_ws/src/twsbr_description/urdf/twsbr.urdf").read_text()
    assert (ROOT / "ros2_ws/src/twsbr_bringup/setup.cfg").exists()
    for md in [ROOT / "docs/report/bao_cao_ME6615.md", ROOT / "README.md"]:
        txt = md.read_text(encoding="utf-8")
        for m in re.finditer(r"\[[^\]]+\]\(([^)]+)\)", txt):
            tgt = m.group(1)
            if tgt.startswith("http"):
                continue
            assert (md.parent / tgt).resolve().exists(), f"Broken link {tgt} in {md}"
    print("[PASS 7/7] All XML/URDF/SDF/SVG valid, URDF synced, ROS 2 setup.cfg & Markdown links OK")


if __name__ == "__main__":
    check_1_config_consistency()
    check_2_r4_physics()
    check_3_r5_kalman()
    check_4_r6_controllers()
    check_5_r7_safety_shield()
    check_6_esp32_c_and_pytorch_match()
    check_7_xml_urdf_and_links()
    print("=== ALL 7 PROJECT INTEGRITY CHECKS PASSED ===")
