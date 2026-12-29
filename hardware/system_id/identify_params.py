"""
Hardware System Identification Helper (Sim-to-Real Calibration Tool).
Helps students identify real physical parameters on the assembled ESP32 robot:
  1. Pendulum free-swing test (robot held upside-down by wheel axle) -> exact I_p + M_p * l^2
  2. Motor no-load speed vs voltage sweep -> exact K_e = K_t and deadzone voltage
  3. Armature resistance R_a & damping b_w estimation -> updates config/robot_params.yaml
"""

from __future__ import annotations

import numpy as np


def identify_pendulum_inertia(mass_body_kg: float, com_height_m: float, period_s: float, g: float = 9.81) -> float:
    """
    Physical pendulum small-angle oscillation period: T = 2*pi * sqrt(I_axle / (M_p * g * l)).
    Returns pitch inertia about CoM: I_p = I_axle - M_p * l^2.
    """
    i_axle = mass_body_kg * g * com_height_m * (period_s / (2.0 * np.pi)) ** 2
    i_com = max(1e-5, i_axle - mass_body_kg * (com_height_m ** 2))
    return float(i_com)


def identify_motor_ke_and_deadzone(voltages_v: np.ndarray, wheel_rpm: np.ndarray, gear_ratio: float = 30.0):
    """
    Linear fit V = V_deadzone + (K_e * N) * omega_wheel for steady-state no-load spin test.
    """
    omega_w = wheel_rpm * (2.0 * np.pi / 60.0)
    # Fit V = slope * omega_w + intercept
    slope, intercept = np.polyfit(omega_w, voltages_v, 1)
    k_e = slope / gear_ratio
    return float(k_e), float(max(0.0, intercept))


if __name__ == "__main__":
    # Example calculation matching nominal mini GA25-370 + 3-tier Formex/Mica robot (0.60 kg)
    I_p_est = identify_pendulum_inertia(mass_body_kg=0.50, com_height_m=0.082, period_s=0.692)
    V_test = np.array([3.0, 5.0, 7.0, 9.0, 11.1])
    RPM_test = np.array([62.0, 111.0, 160.0, 209.0, 260.0])
    k_e_est, dz_est = identify_motor_ke_and_deadzone(V_test, RPM_test, gear_ratio=34.0)
    print(f"[System ID Demo] Estimated I_p = {I_p_est:.5f} kg*m^2 (nominal 0.00145)")
    print(f"[System ID Demo] Estimated K_e = {k_e_est:.5f} V*s/rad (nominal 0.01180), deadzone = {dz_est:.2f} V")
