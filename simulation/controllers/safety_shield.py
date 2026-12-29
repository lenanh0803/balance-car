"""
R7 Independent 3-Level Safety Shield (Supervisory Safety Layer).
Completely decoupled from the RL neural policy:
  Level 1: Action Conditioning (voltage saturation |u| <= u_max + slew-rate |du| <= du_max).
  Level 2: Lyapunov / Safe-Envelope Supervisory Fallback Shield:
           When |theta| > theta_warn (18 deg) or Lyapunov energy exceeds safe threshold,
           predicts 1-step-ahead pitch energy under u_rl. If u_rl drives the robot deeper
           toward instability, smoothly overrides with the certified LQR fallback action.
  Level 3: Hard E-Stop cutoff (|theta| > 45 deg, V_bat < 9.9 V, or IMU timeout > 50 ms).
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, Optional, Tuple
import numpy as np

from modeling.twsbr_dynamics import RobotParams, TWSBRDynamics
from simulation.controllers.lqr_controller import LQRController


@dataclass
class SafetyConfig:
    u_max: float = 11.1
    du_max: float = 3.5               # max voltage jump per 5 ms step [V]
    theta_warn_rad: float = 0.314159  # 18 deg supervisory check threshold
    theta_fail_rad: float = 0.785398  # 45 deg hard E-stop cutoff
    vbat_min_v: float = 9.9           # 3S 18650 low-voltage cutoff
    imu_timeout_ms: float = 50.0      # watchdog limit


class SafetyShield:
    """Independent 3-level supervisory safety shield for RL & classical controllers."""

    def __init__(
        self,
        params: Optional[RobotParams] = None,
        cfg: Optional[SafetyConfig] = None,
    ):
        self.params = params if params is not None else RobotParams.from_yaml()
        self.cfg = cfg if cfg is not None else SafetyConfig(u_max=self.params.u_max)
        self.dyn = TWSBRDynamics(self.params)
        self.Ad, self.Bd = self.dyn.discretize(self.params.dt)
        self.fallback_lqr = LQRController(self.params)
        self.reset()

    def reset(self) -> None:
        self.u_prev = 0.0
        self.estop_latched = False
        self.l2_latched = False
        self.total_steps = 0
        self.interventions_l2 = 0
        self.interventions_l1_slew = 0
        self.fallback_lqr.reset()

    def filter_action(
        self,
        u_cmd: float,
        state: np.ndarray,
        x_ref: float = 0.0,
        v_ref: float = 0.0,
        v_bat: float = 11.1,
        imu_age_ms: float = 0.0,
    ) -> Tuple[float, Dict[str, object]]:
        c = self.cfg
        self.total_steps += 1
        x, x_dot, theta, theta_dot = state
        info: Dict[str, object] = {
            "level": 0,
            "reason": "nominal",
            "u_raw": float(u_cmd),
            "u_safe": float(u_cmd),
        }

        # --- LEVEL 3: Hard E-Stop Cutoff ---
        if (
            self.estop_latched
            or abs(theta) > c.theta_fail_rad
            or v_bat < c.vbat_min_v
            or imu_age_ms > c.imu_timeout_ms
        ):
            self.estop_latched = True
            self.u_prev = 0.0
            reason = (
                "fall_cutoff"
                if abs(theta) > c.theta_fail_rad
                else ("low_battery" if v_bat < c.vbat_min_v else "imu_timeout")
            )
            info.update({"level": 3, "reason": reason, "u_safe": 0.0})
            return 0.0, info

        # --- LEVEL 2: Lyapunov / Pitch-Envelope Supervisory Shield ---
        u_work = float(np.clip(u_cmd, -c.u_max, c.u_max))

        # Release L2 latch only after robot safely returns to upright core (Schmitt hysteresis)
        if self.l2_latched and abs(theta) < 0.105 and abs(theta_dot) < 0.5:
            self.l2_latched = False

        # Trigger supervisory check if pitch exceeds warning envelope OR L2 already latched
        in_danger_zone = (
            self.l2_latched
            or (abs(theta) >= c.theta_warn_rad)
            or (abs(theta) > 0.22 and (theta * theta_dot > 0.15))
        )
        if in_danger_zone:
            # Emergency survival mode: prioritize upright stabilization (x_ref_safe = x)
            err_pitch = np.array([0.0, x_dot, theta, theta_dot], dtype=np.float64)
            u_lqr = self.fallback_lqr.compute(state, x_ref=x, v_ref=0.0)

            s_next_rl = self.Ad @ err_pitch + self.Bd[:, 0] * u_work
            s_next_lqr = self.Ad @ err_pitch + self.Bd[:, 0] * u_lqr
            # Pitch-focused Lyapunov energy (survival supersedes position tracking!)
            E_now = 100.0 * (theta ** 2) + 8.0 * (theta_dot ** 2)
            E_rl = 100.0 * (s_next_rl[2] ** 2) + 8.0 * (s_next_rl[3] ** 2)
            E_lqr = 100.0 * (s_next_lqr[2] ** 2) + 8.0 * (s_next_lqr[3] ** 2)

            opposes_lqr = (u_work * u_lqr) < 0.0
            if self.l2_latched or opposes_lqr or (E_rl > E_lqr + 0.05 and (E_rl > E_now or abs(theta) >= c.theta_warn_rad)):
                u_work = u_lqr
                self.l2_latched = True
                self.interventions_l2 += 1
                info.update({"level": 2, "reason": "lqr_lyapunov_fallback"})

        # --- LEVEL 1: Saturation & Slew-Rate Limiter (bypassed during L2 emergency rescue) ---
        u_sat = float(np.clip(u_work, -c.u_max, c.u_max))
        du = u_sat - self.u_prev
        if info["level"] != 2 and abs(du) > c.du_max:
            u_safe = self.u_prev + float(np.sign(du)) * c.du_max
            self.interventions_l1_slew += 1
            if info["level"] == 0:
                info.update({"level": 1, "reason": "slew_rate_clamped"})
        else:
            u_safe = u_sat

        self.u_prev = u_safe
        info["u_safe"] = u_safe
        return u_safe, info

    @property
    def intervention_rate(self) -> float:
        return self.interventions_l2 / max(1, self.total_steps)
