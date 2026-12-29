# Kế hoạch Thực thi 14 Ngày – Đồ án ME6615 (Đề tài số 5: Robot Cân bằng Hai bánh Tự học)

> **Cấu hình đã chốt:**
> - **Mô phỏng & Phần mềm:** ROS 2 (Humble/Jazzy) + Gazebo Harmonic / Webots + Python (`NumPy`, `SciPy`, `Gymnasium`, `PyTorch`, `Stable-Baselines3`)
> - **Phần cứng:** ESP32 DevKit V1 (Arduino IDE), 2× động cơ DC giảm tốc GA25-370 12V 280 RPM có Encoder, driver TB6612FNG, IMU MPU6050, pin 3× 18650 (11.1V) + đo áp ADC cầu chia áp $33\text{k}\Omega/10\text{k}\Omega$ (~605k VNĐ, ~200k/thành viên)
> - **Quy mô nhóm:** 3 thành viên — **Thời hạn nộp:** 14 ngày (2 tuần)

---

## 1. Phân vai Nhóm 3 Người (Song song hóa tối đa trong 14 ngày)

| Vai trò | Phụ trách chính | Yêu cầu môn học | Đầu ra chính |
| :--- | :--- | :--- | :--- |
| **Thành viên 1 (Trưởng nhóm – Cơ khí & Điện–Cảm biến)** | Thiết kế cơ khí, cắt/in khung 3 tầng, lắp ráp phần cứng, hàn mạch, đo thông số System ID, quay video robot thật | **R1, R2, R3, R5** | Bản vẽ/URDF, BOM & ngân sách công suất, mạch điện + robot thật, dữ liệu System ID |
| **Thành viên 2 (Mô hình hóa Bond Graph & Điều khiển kinh điển)** | Vẽ Bond Graph (20-sim/SVG), gán nhân quả, rút phương trình trạng thái, kiểm chứng mô hình, thiết kế PID (anti-windup), LQR, MPC | **R4, R6, R8** | Sơ đồ Bond Graph + phương trình trạng thái, code & kết quả PID/LQR/MPC, Chương 4 & 6 báo cáo |
| **Thành viên 3 (AI/RL, ROS 2 & Firmware ESP32)** | Môi trường Gymnasium + Domain Randomization, huấn luyện SAC/PPO + Safety Shield, tích hợp ROS 2 + Gazebo/Webots, export C `rl_policy.h` lên ESP32 | **R7, R8, Hardware SW** | Trọng số RL, gói ROS 2/Webots, firmware ESP32 + telemetry, benchmark T1–T5, Chương 7 & 8 |

---

## 2. Lộ trình Sprint 14 Ngày

| Ngày | Công việc trọng tâm | Đầu ra kiểm tra được |
| :---: | :--- | :--- |
| **Ngày 1–2** | Chốt đề cương R1 (câu hỏi kỹ thuật, giả thuyết, ≥ 5 chỉ tiêu định lượng, kiến trúc 3 luồng); chốt thiết kế cơ khí R2, hệ điện R3, URDF & mua ngay linh kiện phần cứng | `docs/proposal_milestone1/de_cuong.md`, `hardware/urdf/twsbr.urdf`, `hardware/electronics/power_budget.md` |
| **Ngày 3–4** | Xây dựng & kiểm chứng mô hình Bond Graph (R4): sơ đồ gán nhân quả, phương trình trạng thái, kiểm chứng chéo Bond Graph vs Euler–Lagrange vs tuyến tính | `modeling/bond_graph/`, `modeling/validation/validate_models.py`, đồ thị kiểm chứng |
| **Ngày 5–6** | Cài đặt mô hình cảm biến + Kalman Filter (R5), Cascade PID (anti-windup), LQR/LQI, MPC (R6); gia công & lắp ráp khung + hàn mạch ESP32 | `simulation/controllers/`, khung robot & mạch điện lắp xong, test nguồn an toàn |
| **Ngày 7–9** | Huấn luyện RL (SAC + đối chứng PPO) đa seed với Domain Randomization, cài đặt Safety Shield độc lập 3 mức (R7); test firmware đọc IMU/Encoder/Kalman & PID/LQR trên ESP32 thật | `ai_rl/weights/`, đường cong học, robot thật cân bằng ổn định bằng PID & LQR |
| **Ngày 10–11** | Chạy toàn bộ benchmark SIL trên bộ kịch bản Test tách biệt T1–T5 (R8); tích hợp gói ROS 2 + Gazebo & Webots; export `rl_policy.h` nạp ESP32 chạy thực tế + ghi log Sim-to-Real | `ros2_ws/`, `simulation/webots/`, `results/sim_logs/`, `results/figures/`, log robot thật |
| **Ngày 12–13** | Hoàn thiện Báo cáo kỹ thuật 20–30 trang (đủ 10 chương + phụ lục AI), dựng Video demo 2–5 phút (mô phỏng + phần cứng thật), làm Slide 10–12 phút | `docs/report/`, `docs/slides/`, `docs/video/` |
| **Ngày 14** | Rà soát Checklist R1–R8, kiểm tra chạy lại toàn bộ từ `README.md`, đóng gói nộp LMS/GitHub và tổng duyệt Q&A | 5 sản phẩm nộp hoàn chỉnh |

---

## 3. Ánh xạ 1-1 Yêu cầu Môn học (R1–R8) với Tệp trong Dự án

| Yêu cầu | Tệp triển khai trong kho mã nguồn |
| :--- | :--- |
| **R1 – Yêu cầu & Kiến trúc** | `docs/proposal_milestone1/de_cuong.md`, `docs/report/bao_cao_ME6615.md` (Ch. 1–2) |
| **R2 – Thiết kế cơ khí & URDF** | `hardware/cad/mechanical_design.md`, `hardware/urdf/twsbr.urdf`, `hardware/cad/generate_stl.py` |
| **R3 – Thiết kế hệ điện** | `hardware/electronics/electrical_design.md` (BOM, sơ đồ nối dây ESP32, ngân sách công suất & pin) |
| **R4 – Bond Graph & Động lực học** | `modeling/bond_graph/bond_graph_model.md`, `modeling/bond_graph/twsbr_bond_graph.svg`, `modeling/twsbr_dynamics.py`, `modeling/validation/validate_models.py` |
| **R5 – Cảm biến & Kalman Filter** | `simulation/controllers/state_estimator.py`, `firmware/esp32_twsbr/kalman_filter.h` |
| **R6 – PID, LQR, MPC** | `simulation/controllers/pid_controller.py`, `lqr_controller.py`, `mpc_controller.py` |
| **R7 – RL (SAC/PPO) & Safety Shield** | `ai_rl/env/twsbr_env.py`, `ai_rl/train/train_rl.py`, `simulation/controllers/safety_shield.py`, `ai_rl/export_c/export_policy_to_c.py` |
| **R8 – ROS 2 / Gazebo / Webots & Benchmark SIL** | `ros2_ws/src/twsbr_description/`, `ros2_ws/src/twsbr_bringup/`, `simulation/webots/`, `ai_rl/eval/run_benchmarks.py`, `firmware/esp32_twsbr/` |
