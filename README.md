# ME6615 – Đề tài số 5: Robot Cân bằng Hai bánh Mini Tự học (TWSBR)
### Full-Stack Student Build (~605k VNĐ): Bond Graph · ROS 2 / Gazebo / Webots · Deep RL (PPO/SAC) · Safety Shield · ESP32 + GA25-370

Kho mã nguồn, mô hình và tài liệu hoàn chỉnh cho Bài tập lớn học phần **ME6615 – Hệ thống Cơ điện tử Thông minh** (Nhóm 3 thành viên — cấu hình phần cứng mini $0.60\text{ kg}$, ~200k VNĐ/thành viên).

---

## 1. Môi trường & Phiên bản Thư viện (Reproducibility)

- **Python:** `3.9.6` (venv tại `.venv/`)
- **Các thư viện đã kiểm chứng (`requirements.txt`):**
  - `numpy==1.26.4`, `scipy==1.13.1`, `matplotlib==3.9.4`, `pandas==2.3.3`, `pyyaml==6.0.3`
  - `torch==2.8.0`, `gymnasium==1.1.1`, `stable-baselines3==2.7.1`
- **Hạt giống ngẫu nhiên cố định (`config/robot_params.yaml`):**
  - Global seed: `42`
  - RL Train seeds: `[101, 102, 103]`
  - Validation set seed: `2026` (12 kịch bản cố định)
  - Held-out Test set seed: `9999` (5 kịch bản chuẩn T1–T5, bao gồm tải OOD $+50\%$ [$+250\text{ g}$] & xung đẩy $1.2\text{ N}$)
- **Mô phỏng 3D:** ROS 2 (Humble / Jazzy) + Gazebo Harmonic **hoặc** Webots `R2023b+`
- **Phần cứng:** ESP32 DevKit + Arduino IDE (ESP32 Board Package v3.x)

---

## 2. Hướng dẫn Cài đặt & Tái lập Toàn bộ Kết quả (One-by-One)

```bash
# 1. Tạo và kích hoạt môi trường ảo Python
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt

# 2. Kiểm chứng mô hình Bond Graph R4 (tạo fig01_bond_graph_validation.png)
python modeling/validation/validate_models.py

# 3. Kiểm chứng Cảm biến, Kalman Filter R5 & PID/LQR/MPC R6 (tạo fig02_sensor_kalman_filter.png)
python simulation/controllers/verify_r5_r6.py

# 4. Huấn luyện RL (SAC & PPO qua 3 seeds + Domain Randomization -> tạo fig03_rl_learning_curves.png)
#    (Trọng số đã huấn luyện sẵn lưu tại ai_rl/weights/best_ppo.zip & best_sac.zip)
python ai_rl/train/train_rl.py

# 5. Chạy toàn bộ Benchmark vòng kín SIL trên tập Test T1–T5 (tạo benchmark_summary.csv, fig04, fig05)
python ai_rl/eval/run_benchmarks.py

# 6. Kiểm chứng tiêm lỗi Lớp bảo vệ an toàn 3 mức Safety Shield (tạo fig06_safety_shield_verification.png)
python ai_rl/eval/verify_safety_shield.py

# 7. Xuất trọng số mạng Actor RL sang C header cho ESP32 (firmware/esp32_twsbr/rl_policy.h)
python ai_rl/export_c/export_policy_to_c.py --algo ppo

# 8. Chạy kiểm thử tự động toàn dự án (7 kiểm tra vật lý, điều khiển, Shield, biên dịch C, URDF & link)
python tests/run_all_checks.py
```

---

## 3. Chạy Mô phỏng 3D (ROS 2 + Gazebo hoặc Webots)

### Cách A: Chạy trên ROS 2 + Gazebo Harmonic (Ubuntu 22.04/24.04 hoặc Docker)
```bash
cd ros2_ws
colcon build --symlink-install
source install/setup.bash

# Khởi chạy mô phỏng vòng kín với RL PPO + Safety Shield (hoặc pid | lqr | mpc | rl_raw)
ros2 launch twsbr_bringup bringup_sim.launch.py controller_type:=rl_shield init_pitch:=0.1745

# Điều khiển tiến/lùi thử nghiệm qua /cmd_vel
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}, angular: {z: 0.0}}"
```

### Cách B: Chạy trực tiếp trên Webots (Native macOS / Linux / Windows)
1. Cài [Webots](https://cyberbotics.com/) (R2023b trở lên).
2. Mở file thế giới: `simulation/webots/worlds/twsbr_world.wbt`.
3. Trỏ Python của Webots tới `.venv/bin/python` (trong *Preferences → General → Python command*).
4. Đặt biến môi trường `TWSBR_CTRL=rl_shield` (hoặc `pid`, `lqr`, `mpc`) và nhấn **Play**.

---

## 4. Nạp Firmware & Chạy trên Phần cứng Thật (ESP32)

1. Lắp ráp phần cứng mini (~605k VNĐ: 2× GA25-370 12V 280 RPM, TB6612FNG, ESP32 DevKit V1, MPU6050, 3× 18650 + cầu chia áp $33\text{k}\Omega/10\text{k}\Omega$) theo [hardware/cad/mechanical_design.md](hardware/cad/mechanical_design.md) và [hardware/electronics/electrical_design.md](hardware/electronics/electrical_design.md).
2. Mở `firmware/esp32_twsbr/esp32_twsbr.ino` bằng **Arduino IDE** (đã có sẵn `kalman_filter.h`, `safety_shield.h`, và `rl_policy.h` xuất từ bước 7; lưu ý kiểm tra `ENCODER_CPR`: `1496.0f` cho bản GA25-370 tỷ số truyền 1:34 hoặc `937.0f` cho bản 1:21.3).
3. Chọn Board `ESP32 Dev Module`, biên dịch và nạp xuống ESP32.
4. Giữ thẳng đứng robot 1.5 giây đầu khi khởi động để hiệu chuẩn độ trôi gyro tự động.
5. Dùng **nút nhấn GPIO 4** (hoặc gửi ký tự `'0'`, `'1'`, `'2'` qua Serial 115200) để chuyển nóng giữa:
   - `Mode 0`: Cascade PID (có Anti-Windup)
   - `Mode 1`: Discrete-time LQR
   - `Mode 2`: Embedded RL (PPO) + 3-Level Safety Shield
6. Thu thập log thời gian thực không dây qua Wi-Fi UDP (sau khi bật `ENABLE_WIFI = true`):
   ```bash
   python firmware/telemetry/udp_logger.py --port 5005 --duration 30 --tag real_ppo_shield
   ```

---

## 5. Danh mục 5 Sản phẩm Nộp Cuối kỳ (Chuẩn ME6615)

| Sản phẩm nộp | Đường dẫn trong kho dự án |
| :--- | :--- |
| **1. Đề cương (Mốc 1) & Báo cáo kỹ thuật (10 chương)** | `docs/proposal_milestone1/de_cuong.md`, `docs/report/bao_cao_ME6615.md` |
| **2. Mã nguồn, URDF, ROS 2, Webots & Firmware ESP32** | `modeling/`, `simulation/`, `ai_rl/`, `ros2_ws/`, `firmware/`, `hardware/` |
| **3. Dữ liệu, Trọng số RL & Biểu đồ kết quả** | `ai_rl/weights/`, `results/sim_logs/`, `results/figures/` (`fig01`–`fig06`) |
| **4. Kịch bản Video Demo (2–5 phút)** | `docs/video/video_script.md` |
| **5. Đề cương Slide Bảo vệ & Bộ Q&A (10–12 phút)** | `docs/slides/slide_outline.md` |
