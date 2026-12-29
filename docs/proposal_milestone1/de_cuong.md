# ĐỀ CƯƠNG BÀI TẬP LỚN (MỐC 1)
# Học phần: ME6615 – Hệ thống Cơ điện tử Thông minh

**Đề tài (Gợi ý số 5):** Thiết kế, mô hình hóa Bond Graph, mô phỏng vòng kín và chế tạo **Robot cân bằng hai bánh tự học** sử dụng Học tăng cường sâu (SAC/PPO) kết hợp Lớp bảo vệ an toàn  
**Nhóm thực hiện:** Nhóm 3 thành viên *(Cơ khí–Điện | Mô hình hóa–Điều khiển | AI/RL–ROS 2–Firmware ESP32)*  
**Nền tảng công cụ:** ROS 2 + Gazebo/Webots + Python (PyTorch / Stable-Baselines3 / Gymnasium) + Phần cứng ESP32

---

## 1. Bối cảnh, Câu hỏi Kỹ thuật và Giả thuyết

### 1.1. Bối cảnh và động lực
Robot cân bằng hai bánh (*Two-Wheeled Self-Balancing Robot – TWSBR*) là một hệ cơ điện tử phi tuyến mạnh, mất ổn định tự nhiên (*non-minimum phase, underactuated*) thuộc lớp bài toán con lắc ngược trên xe. Các bộ điều khiển kinh điển như PID và LQR hoạt động tốt quanh điểm làm việc tuyến tính hóa ($\theta \approx 0$), nhưng suy giảm chất lượng hoặc mất ổn định khi hệ chịu **nhiễu xung lực lớn**, **thay đổi tải trọng đột ngột** (làm dịch chuyển khối lượng và chiều cao trọng tâm $l$), **bão hòa điện áp động cơ**, hoặc **sai lệch tham số giữa mô hình và phần cứng thật** (ma sát, độ trễ, độ rơ hộp số).

Đồ án này giải quyết bài toán trên bằng cách thiết kế trọn vẹn một hệ TWSBR từ cơ khí–điện, mô hình hóa **Bond Graph** điện–cơ, xây dựng bộ ba điều khiển kinh điển (**Cascade PID có anti-windup**, **LQR/LQI**, **MPC**), đến phát triển chính sách **Học tăng cường liên tục (RL – SAC/PPO)** tích hợp **Domain Randomization** và **Lớp bảo vệ an toàn độc lập (Safety Shield)**, sau đó kiểm chứng vòng kín trên **ROS 2 + Gazebo/Webots** và triển khai thực tế lên vi điều khiển **ESP32**.

### 1.2. Câu hỏi kỹ thuật (Research Question)
> *“Chính sách điều khiển học tăng cường liên tục (**PPO/SAC** huấn luyện với **Domain Randomization**) kết hợp **Lớp bảo vệ an toàn độc lập (Safety Shield)** có cải thiện đáng kể khả năng chống nhiễu xung lực ($1.2\text{ N}$) và độ bền vững khi tải trọng tăng $+50\%$ ($+250\text{ g}$) so với Cascade PID và LQR/MPC danh định trên robot mini giá rẻ (~605k VNĐ) hay không, đồng thời có thể triển khai thời gian thực trên vi điều khiển ESP32 với độ trễ vòng điều khiển $< 5\text{ ms}$ hay không?”*

### 1.3. Giả thuyết khoa học
- **H1 (Hiệu năng bền vững):** Trên bộ kịch bản kiểm thử độc lập (tăng tải $+50\%$ [$+250\text{ g}$] và xung lực ngang $1.2\text{ N}$), chính sách **RL (PPO/SAC) + Safety Shield** giảm tối thiểu **25% sai số góc tích phân/RMSE** và duy trì **tỷ lệ sống sót $100\%$** so với PID baseline và LQR danh định.
- **H2 (Đảm bảo an toàn):** Lớp bảo vệ an toàn độc lập ngăn chặn hành động RL gây mất ổn định ở vùng biên ($|\theta| \ge 18^\circ$) thông qua cơ chế dự phòng LQR theo điều kiện năng lượng Lyapunov, và ngắt động cơ an toàn trong $\le 20\text{ ms}$ khi $|\theta| > 45^\circ$ hoặc điện áp pin $< 9.9\text{ V}$.
- **H3 (Khả thi nhúng & Sim-to-Real):** Mạng Actor MLP gọn nhẹ ($7 \to 64 \to 64 \to 1$, `float32`) xuất sang mã C thuần chạy trên ESP32 đạt thời gian suy luận $< 1\text{ ms}$ và giữ cân bằng ổn định trên phần cứng thực tế.

---

## 2. Phạm vi, Điều kiện biên và Bảng Yêu cầu Định lượng (R1)

### 2.1. Nhiệm vụ, môi trường và điều kiện biên
- **Nhiệm vụ:** (1) Tự giữ thăng bằng thẳng đứng tại chỗ; (2) Hồi phục cân bằng từ góc lệch ban đầu và khi chịu lực đẩy xung kích; (3) Duy trì cân bằng khi mang tải phụ $+30\%$ đến $+50\%$ trên tầng đỉnh; (4) Di chuyển bám quỹ đạo vị trí/vận tốc tham chiếu trên mặt phẳng ngang.
- **Môi trường:** Mặt sàn phẳng trong nhà (gạch men/sàn gỗ, hệ số ma sát tĩnh $\mu_s \ge 0.5$), không vật cản cao, độ dốc $\le 3^\circ$.
- **Điều kiện biên:** Khối lượng không tải $M_{\text{total}} = 0.60\text{ kg}$ (thân $0.50\text{ kg}$, 2 bánh $0.10\text{ kg}$, kích thước $130 \times 70 \times 160\text{ mm}$); tải bổ sung tối đa $+0.250\text{ kg}$ ($+50\%$ thân); điện áp nguồn danh định $U_{\max} = 11.1\text{ V}$ (3× 18650 2000 mAh); góc hoạt động cho phép $|\theta| \le 45^\circ$.

### 2.2. Bảng Yêu cầu Định lượng (7 chỉ tiêu $\ge 5$ yêu cầu bắt buộc)

| STT | Hạng mục | Chỉ tiêu định lượng mục tiêu | Phương pháp kiểm chứng |
| :--- | :--- | :--- | :--- |
| **Q1** | Sai số góc xác lập | $|\theta_{ss}| \le 1.0^\circ$ (mô phỏng), $\le 2.0^\circ$ (thực tế) | Đứng cân bằng tĩnh 10 s |
| **Q2** | Thời gian xác lập & vọt lố | $t_s \le 1.5\text{ s}$, vọt lố $< 20\%$ với $\theta_0 = 10^\circ$ | Kịch bản test T1 |
| **Q3** | Khả năng chịu nhiễu & tải | Sống sót $100\%$ khi tăng tải $+50\%$ ($+250\text{ g}$) và xung lực $1.2\text{ N}$ ($0.1\text{ s}$) | Kịch bản test T2, T3 (OOD) |
| **Q4** | Tốc độ & sai số bám vị trí | $v_{\max} \ge 0.5\text{ m/s}$; sai số bám $1.0\text{ m}$ đạt $\le \pm 0.05\text{ m}$ | Kịch bản test T4 |
| **Q5** | Tần số lấy mẫu & độ trễ | $f_s = 200\text{ Hz}$ ($T_s = 5\text{ ms}$); thời gian suy luận RL $< 1\text{ ms}$ | Profiling Python & ESP32 timer |
| **Q6** | Năng lượng & thời gian chạy pin | Thời gian hoạt động liên tục $\ge 45\text{ phút}$ (3× 18650 2000 mAh) | Ngân sách công suất + ADC pin |
| **Q7** | Ngưỡng bảo vệ an toàn | Ngắt động cơ trong $\le 20\text{ ms}$ khi $|\theta| > 45^\circ$ hoặc $V_{\text{bat}} < 9.9\text{ V}$ | Kiểm thử fault injection (SIL & thật) |

---

## 3. Kiến trúc Chức năng 3 Luồng (Năng lượng – Vật chất – Thông tin)

1. **Luồng Năng lượng (*Energy Flow*):** Pin 3× 18650 ($11.1\text{ V}$) $\to$ Công tắc nguồn & BMS 3S $\to$ Chia 2 nhánh: (a) Mạch hạ áp Mini360 $5\text{ V}/3.3\text{ V}$ cấp nguồn sạch cho ESP32 DevKit V1, MPU6050, 2× Encoder; (b) Driver cầu H TB6612FNG điều chế PWM 20 kHz cấp năng lượng điện cho 2 động cơ DC GA25-370 $\to$ Biến đổi điện–cơ ($GY$) $\to$ Hộp số ($TF: 1/34$) $\to$ Cơ năng quay bánh xe & nâng trọng tâm thân robot.
2. **Luồng Vật chất (*Material / Mechanical Flow*):** Lực ma sát tiếp xúc giữa lốp cao su 65 mm và mặt sàn tạo phản lực đẩy $F_x$; khay tải tầng trên tiếp nhận khối lượng tải thử nghiệm $\Delta M_p \in [0, 0.250]\text{ kg}$ và truyền tải trọng xuống trục bánh xe qua khung 3 tầng Formex/Mica.
3. **Luồng Thông tin (*Information Flow*):** IMU MPU6050 (I2C 400 kHz) + 2 Encoder vuông pha (1496 CPR) + cầu chia áp ADC đo pin (`GPIO 36`) $\to$ **Kalman Filter** ước lượng trạng thái $\hat{\mathbf{x}} = [\hat{x}, \hat{\dot{x}}, \hat{\theta}, \hat{\dot{\theta}}]^T$ $\to$ **Bộ điều khiển phân cấp** (chọn PID / LQR / MPC / RL PPO) $\to$ **Lớp bảo vệ an toàn độc lập (Safety Shield)** $\to$ Lệnh PWM/DIR tới driver động cơ; đồng thời truyền gói telemetry không dây (Wi-Fi UDP / ROS 2 topic) phục vụ giám sát và đánh giá định lượng.

---

## 4. Phương pháp Kỹ thuật & Phân công Nhóm 3 Người

### 4.1. Công cụ & Kiến trúc phần mềm – phần cứng
- **Cơ khí & Mô phỏng vật lý:** Mô hình 3D URDF chuẩn + môi trường mô phỏng **ROS 2 (Humble/Jazzy) + Gazebo Harmonic / Webots** và trình mô phỏng phi tuyến Python tốc độ cao đồng bộ tham số từ `config/robot_params.yaml`.
- **Mô hình hóa Bond Graph (R4):** Sơ đồ Bond Graph điện–cơ gán nhân quả tích phân đầy đủ, rút phương trình trạng thái và kiểm chứng chéo với phương trình Euler–Lagrange.
- **Điều khiển & AI (R6, R7):**
  - *Baseline:* Cascade PID (vòng ngoài vị trí/vận tốc + vòng trong góc nghiêng có anti-windup & lọc đạo hàm).
  - *Nâng cao:* LQR/LQI rời rạc và Linear MPC có ràng buộc điện áp/góc.
  - *AI:* **PPO & SAC** (so sánh đường cong học trên 3 random seeds) huấn luyện bằng **PyTorch + Stable-Baselines3** với Domain Randomization, đánh giá trên tập kịch bản **Train / Val / Test** tách biệt hoàn toàn, bảo vệ bởi **Safety Shield 3 mức**.
- **Phần cứng (ESP32 DevKit V1):** Firmware thời gian thực 200 Hz (FreeRTOS 2 nhân: Core 1 chạy vòng điều khiển + suy luận mạng RL `rl_policy.h`, Core 0 chạy Wi-Fi UDP telemetry & đo điện áp pin qua cầu chia áp ADC `GPIO 36`).

### 4.2. Phân công nhiệm vụ (Nhóm 3 người – Tiến độ 2 tuần)
- **Thành viên 1 (Trưởng nhóm – Cơ khí, Điện & Thực nghiệm):** Thiết kế cơ khí/URDF, ngân sách công suất & lắp ráp phần cứng ESP32, đo System ID, thực nghiệm & quay video.
- **Thành viên 2 (Mô hình hóa & Điều khiển):** Mô hình Bond Graph (R4), kiểm chứng phương trình trạng thái, thiết kế & tinh chỉnh Cascade PID, LQR/LQI, MPC (R6).
- **Thành viên 3 (AI/RL, ROS 2 & Firmware):** Môi trường Gymnasium + huấn luyện SAC/PPO + Safety Shield (R7), gói ROS 2 + Gazebo/Webots (R8), export `rl_policy.h` & firmware ESP32.
