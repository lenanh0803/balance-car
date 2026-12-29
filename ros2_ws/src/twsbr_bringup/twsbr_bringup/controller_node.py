"""
ROS 2 Closed-Loop Balancing Controller Node (200 Hz).
Subscribes:
  - /twsbr/imu (sensor_msgs/Imu)
  - /twsbr/joint_states (sensor_msgs/JointState)
  - /cmd_vel (geometry_msgs/Twist)
Publishes:
  - /model/twsbr_mini_me6615/joint/left_wheel_joint/cmd_force (std_msgs/Float64)
  - /model/twsbr_mini_me6615/joint/right_wheel_joint/cmd_force (std_msgs/Float64)
  - /twsbr/safety_status (std_msgs/String)
  - /twsbr/telemetry (std_msgs/Float64MultiArray: [x, x_dot, theta, theta_dot, u_raw, u_safe, shield_level])
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float64, Float64MultiArray, String

# Locate project root robustly (works both in source tree and after colcon install)
def _find_project_root() -> Path:
    for p in Path(__file__).resolve().parents:
        if (p / "config" / "robot_params.yaml").exists():
            return p
    return Path(__file__).resolve().parents[4]


PROJECT_ROOT = _find_project_root()
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from ai_rl.env.twsbr_env import TWSBREnv
from modeling.twsbr_dynamics import RobotParams
from simulation.controllers.lqr_controller import LQRController
from simulation.controllers.mpc_controller import LinearMPCController
from simulation.controllers.pid_controller import CascadePIDController
from simulation.controllers.safety_shield import SafetyShield
from simulation.controllers.state_estimator import PitchKalmanFilter


class TWSBRControllerNode(Node):
    def __init__(self):
        super().__init__("twsbr_controller_node")

        self.declare_parameter("controller_type", "rl_shield")  # pid | lqr | mpc | rl_raw | rl_shield
        self.declare_parameter("rl_algo", "ppo")  # ppo | sac
        self.declare_parameter("rl_model_path", str(PROJECT_ROOT / "ai_rl" / "weights" / "best_ppo.zip"))
        self.declare_parameter("use_safety_shield", True)

        self.ctrl_type = self.get_parameter("controller_type").get_parameter_value().string_value
        self.use_shield = self.get_parameter("use_safety_shield").get_parameter_value().bool_value
        model_path = self.get_parameter("rl_model_path").get_parameter_value().string_value

        self.params = RobotParams.from_yaml(PROJECT_ROOT / "config" / "robot_params.yaml")
        self.kf = PitchKalmanFilter(dt=self.params.dt)
        self.shield = SafetyShield(self.params)

        self.pid = CascadePIDController()
        self.lqr = LQRController(self.params)
        self.mpc = LinearMPCController(self.params)
        self.rl_model = None
        if self.ctrl_type in ("rl_raw", "rl_shield"):
            rl_algo = self.get_parameter("rl_algo").get_parameter_value().string_value.lower()
            if rl_algo == "sac":
                from stable_baselines3 import SAC
                self.rl_model = SAC.load(model_path, device="cpu")
            else:
                from stable_baselines3 import PPO
                self.rl_model = PPO.load(model_path, device="cpu")
            self.get_logger().info(f"Loaded {rl_algo.upper()} RL policy from {model_path}")

        # Latest sensor values
        self.x_meas = 0.0
        self.theta_acc = 0.0
        self.gyro_y = 0.0
        self.last_imu_time = self.get_clock().now()
        self.u_prev = 0.0
        self.x_ref = 0.0
        self.v_ref = 0.0
        self.yaw_rate_ref = 0.0

        self.create_subscription(Imu, "/twsbr/imu", self._imu_cb, 10)
        self.create_subscription(JointState, "/twsbr/joint_states", self._joint_cb, 10)
        self.create_subscription(Twist, "/cmd_vel", self._cmd_vel_cb, 10)

        self.pub_left = self.create_publisher(
            Float64, "/model/twsbr_mini_me6615/joint/left_wheel_joint/cmd_force", 10
        )
        self.pub_right = self.create_publisher(
            Float64, "/model/twsbr_mini_me6615/joint/right_wheel_joint/cmd_force", 10
        )
        self.pub_safety = self.create_publisher(String, "/twsbr/safety_status", 10)
        self.pub_telem = self.create_publisher(Float64MultiArray, "/twsbr/telemetry", 10)

        self.create_timer(self.params.dt, self._control_loop)
        self.get_logger().info(f"TWSBR ROS 2 Controller started (mode={self.ctrl_type}, 200 Hz)")

    def _imu_cb(self, msg: Imu):
        ax = msg.linear_acceleration.x
        az = msg.linear_acceleration.z
        self.theta_acc = math.atan2(ax, az)
        self.gyro_y = msg.angular_velocity.y
        self.last_imu_time = self.get_clock().now()

    def _joint_cb(self, msg: JointState):
        if "left_wheel_joint" in msg.name and "right_wheel_joint" in msg.name:
            idx_l = msg.name.index("left_wheel_joint")
            idx_r = msg.name.index("right_wheel_joint")
            avg_phi = 0.5 * (msg.position[idx_l] + msg.position[idx_r])
            self.x_meas = avg_phi * self.params.r
        elif len(msg.position) >= 2:
            avg_phi = 0.5 * (msg.position[0] + msg.position[1])
            self.x_meas = avg_phi * self.params.r

    def _cmd_vel_cb(self, msg: Twist):
        # Limit speed <= 0.35 m/s to preserve GA25-370 back-EMF torque reserve
        self.v_ref = float(np.clip(msg.linear.x, -0.35, 0.35))
        self.yaw_rate_ref = float(np.clip(msg.angular.z, -2.0, 2.0))

    def _control_loop(self):
        self.x_ref += self.v_ref * self.params.dt
        s_hat = self.kf.update(self.x_meas, self.theta_acc, self.gyro_y)
        imu_age_ms = (self.get_clock().now() - self.last_imu_time).nanoseconds * 1e-6

        if self.ctrl_type == "pid":
            u_raw = self.pid.compute(s_hat, self.x_ref, 0.0)
        elif self.ctrl_type == "lqr":
            u_raw = self.lqr.compute(s_hat, self.x_ref, 0.0)
        elif self.ctrl_type == "mpc":
            u_raw = self.mpc.compute(s_hat, self.x_ref, 0.0)
        else:
            obs = TWSBREnv.build_obs(s_hat, self.x_ref, 0.0, self.u_prev, self.params.u_max)
            act, _ = self.rl_model.predict(obs, deterministic=True)
            u_raw = float(act[0]) * self.params.u_max

        if self.use_shield and self.ctrl_type != "rl_raw":
            u_safe, s_info = self.shield.filter_action(
                u_raw, s_hat, self.x_ref, self.v_ref, v_bat=11.1, imu_age_ms=imu_age_ms
            )
        else:
            u_safe = float(np.clip(u_raw, -self.params.u_max, self.params.u_max))
            s_info = {"level": 0, "reason": "unshielded"}

        self.u_prev = u_safe

        # Convert motor voltage to wheel torque via Bond Graph motor law (per wheel = 0.5 * tau_w)
        omega_rel = (s_hat[1] / self.params.r) - s_hat[3]
        tau_total = self.params.alpha * u_safe - self.params.beta * omega_rel
        tau_turn = 0.08 * self.yaw_rate_ref
        tau_l = 0.5 * tau_total - tau_turn
        tau_r = 0.5 * tau_total + tau_turn

        msg_l, msg_r = Float64(), Float64()
        msg_l.data = float(tau_l)
        msg_r.data = float(tau_r)
        self.pub_left.publish(msg_l)
        self.pub_right.publish(msg_r)

        s_msg = String()
        s_msg.data = f"L{s_info['level']}:{s_info['reason']}"
        self.pub_safety.publish(s_msg)

        t_msg = Float64MultiArray()
        t_msg.data = [
            float(s_hat[0]), float(s_hat[1]), float(s_hat[2]), float(s_hat[3]),
            float(u_raw), float(u_safe), float(s_info["level"]),
        ]
        self.pub_telem.publish(t_msg)


def main(args=None):
    rclpy.init(args=args)
    node = TWSBRControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
