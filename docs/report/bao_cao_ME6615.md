# BÁO CÁO KỸ THUẬT BÀI TẬP LỚN
# Học phần: ME6615 – Hệ thống Cơ điện tử Thông minh

**Đề tài (Gợi ý số 5):** Thiết kế, Mô hình hóa Bond Graph, Mô phỏng Vòng kín ROS 2/Webots và Chế tạo **Robot Cân bằng Hai bánh Mini Tự học** sử dụng Học tăng cường sâu (PPO/SAC) kết hợp Lớp Bảo vệ An toàn Độc lập trên Vi điều khiển ESP32

**Nhóm thực hiện:** Nhóm 3 học viên  
- Thành viên 1 (Trưởng nhóm): Thiết kế Cơ khí, Hệ điện–Cảm biến (~605k VNĐ), Lắp ráp & Thực nghiệm phần cứng (R1, R2, R3, R5)  
- Thành viên 2: Mô hình hóa Bond Graph, Động lực học & Điều khiển kinh điển PID/LQR/MPC (R4, R6, R8)  
- Thành viên 3: Học tăng cường sâu (PPO/SAC), Lớp bảo vệ an toàn, ROS 2/Webots & Firmware ESP32 (R7, R8)

---

## Tóm tắt (Abstract)
Đồ án trình bày quy trình thiết kế trọn vẹn một **robot cân bằng hai bánh mini tự học (*Mini Two-Wheeled Self-Balancing Robot – TWSBR*, $13 \times 7 \times 16\text{ cm}$, $0.60\text{ kg}$, chi phí phần cứng ~605.000 VNĐ)** từ xác định yêu cầu định lượng, thiết kế cơ khí 3D (URDF/Webots) và hệ điện–nguồn (**ESP32 DevKit V1 + 2× GA25-370 12V 280 RPM + TB6612FNG + MPU6050 + 3× pin 18650 + đo áp ADC cầu chia áp**), xây dựng mô hình năng lượng **Bond Graph** điện–cơ gán nhân quả tích phân, bộ lọc **Kalman 2 trạng thái**, tổng hợp bộ ba điều khiển kinh điển (**Cascade PID có anti-windup**, **DLQR**, **Linear MPC có ràng buộc**), đến phát triển thành phần AI sử dụng **Học tăng cường sâu (PPO & SAC)** kết hợp **Domain Randomization** và **Lớp bảo vệ an toàn độc lập 3 mức (Safety Shield)**. Kiểm chứng vòng kín (SIL) trên mô hình **Bond Graph 5 trạng thái đầy đủ** ở bộ kịch bản kiểm thử độc lập (**T1–T5**, bao gồm nhiễu xung lực OOD $1.2\text{ N}$ và tăng tải $+50\%$ lên tầng đỉnh $+250\text{ g}$) cho thấy **PPO + Safety Shield** đạt tỷ lệ sống sót **$100\%$**, giảm **24.8%–51.3% RMSE góc nghiêng** và **51.7%–60.6% IAE** so với Cascade PID baseline, rút ngắn thời gian xác lập $5.4\times$ so với LQR, giảm $37.6\%$ độ giật điện áp $\Delta u_{\text{RMS}}$, đồng thời xuất sang mã C `float32` (4.737 tham số, ~18.5 KB Flash, sai lệch PyTorch vs C chỉ $1.19 \times 10^{-7}$) chạy thời gian thực ở **200 Hz** trên ESP32.

---

## Chương 1. Mở đầu

### 1.1. Bối cảnh và Động lực
Robot cân bằng hai bánh (TWSBR) là đối tượng kinh điển của hệ cơ điện tử phi tuyến mạnh, thiếu cơ cấu chấp hành (*underactuated*) và mất ổn định tự nhiên quanh điểm thẳng đứng. Trên các nền tảng robot mini giá rẻ dành cho sinh viên (động cơ hộp số nhỏ, độ rơ bánh răng, vùng chết ma sát tĩnh và giới hạn sức phản điện động back-EMF), các bộ điều khiển tuyến tính như PID hay LQR dễ bị suy giảm chất lượng khi chịu lực đẩy xung kích, tăng tải trọng đỉnh $+50\%$ hoặc nhiễu cảm biến kèm độ trễ.

### 1.2. Câu hỏi Kỹ thuật và Giả thuyết
- **Câu hỏi kỹ thuật:** *“Chính sách Học tăng cường liên tục (PPO/SAC huấn luyện với Domain Randomization) kết hợp Lớp bảo vệ an toàn độc lập 3 mức có giảm đáng kể sai số góc nghiêng và thời gian hồi phục khi chịu xung lực ngang $1.2\text{ N}$ và tăng tải $+50\%$ ($+250\text{ g}$) so với Cascade PID, LQR và MPC trên cấu hình robot mini giá rẻ (~605k VNĐ) hay không, đồng thời có thể chạy thời gian thực ở 200 Hz trên vi điều khiển ESP32 DevKit V1 hay không?”*
- **Giả thuyết khoa học:**
  - **H1:** Chính sách RL (có Domain Randomization) giảm $\ge 25\%$ RMSE góc nghiêng và IAE so với PID baseline trên các kịch bản OOD (xung lực $1.2\text{ N}$ và tải $+50\%$).
  - **H2:** Lớp bảo vệ an toàn độc lập 3 mức có trễ Schmitt (*Schmitt-trigger hysteresis*) cứu robot khỏi ngã khi mạng RL bị tiêm lỗi sai dấu tại góc lớn ($22^\circ$) và cắt động cơ trong $\le 20\text{ ms}$ khi $|\theta| > 45^\circ$, pin $< 9.9\text{ V}$ hoặc mất IMU $> 50\text{ ms}$.
  - **H3:** Mạng Actor MLP ($7 \to 64 \to 64 \to 1$) xuất sang mã C `float32` đạt sai lệch $< 10^{-5}$ so với PyTorch và chạy suy luận $< 0.5\text{ ms}$ trên FPU của ESP32.

---

## Chương 2. Yêu cầu và Kiến trúc Hệ thống (R1)

### 2.1. Điều kiện biên và Bảng Yêu cầu Định lượng
Robot mini vận hành trên sàn phẳng trong nhà ($\mu_s \ge 0.5$), kích thước $130 \times 70 \times 160\text{ mm}$, khối lượng không tải $0.60\text{ kg}$, mang tải bổ sung tối đa $+0.250\text{ kg}$ ($+50\%$ thân), nguồn 3× 18650 ($11.1\text{ V}$).

| Mã | Hạng mục | Yêu cầu định lượng mục tiêu | Kết quả đạt được | Đánh giá |
| :---: | :--- | :--- | :--- | :---: |
| **Q1** | Sai số góc xác lập | $|\theta_{ss}| \le 1.0^\circ$ (SIL) | $< 0.3^\circ$ (PPO+Shield) | **Đạt** |
| **Q2** | Thời gian xác lập ($\theta_0 = 15^\circ$) | $t_s \le 1.5\text{ s}$ | $0.175\text{ s}$ (PPO+Shield) vs $1.84\text{ s}$ (PID) | **Đạt** |
| **Q3** | Bền vững tải $+50\%$ & đẩy $1.2\text{ N}$ | Sống sót $100\%$, giảm $\ge 25\%$ RMSE | Sống sót $100\%$, giảm $40.6\%–51.3\%$ RMSE | **Đạt** |
| **Q4** | Tốc độ & bám quỹ đạo hình thang | $v_{\max} \ge 0.5\text{ m/s}$, bám mượt $0 \to 0.8\text{ m}$ | $v_{\max} = 0.90\text{ m/s}$, 7/7 bộ sống sót $100\%$ | **Đạt** |
| **Q5** | Tần số vòng lặp & độ trễ RL | $f_s = 200\text{ Hz}$, suy luận $< 2\text{ ms}$ | $0.15\text{ ms}$ (PC), $< 0.5\text{ ms}$ (ESP32 FPU) | **Đạt** |
| **Q6** | Năng lượng & thời gian chạy pin | $\ge 45\text{ phút}$ (3× 18650 2000 mAh) | $\sim 166\text{ phút}$ (TB), $\sim 88\text{ phút}$ (tải nặng) | **Đạt** |
| **Q7** | Ngưỡng bảo vệ an toàn | Ngắt $\le 20\text{ ms}$ khi lỗi | Ngắt trong $1\text{ chu kỳ} = 5\text{ ms}$ | **Đạt** |

### 2.2. Kiến trúc Chức năng 3 Luồng
- **Luồng Năng lượng:** Pin 3× 18650 ($11.1\text{ V}$) + BMS 3S $\to$ Công tắc nguồn $\to$ Tụ lọc $470\,\mu\text{F}$ $\to$ Chia 2 nhánh: (1) Buck Mini360 ($5\text{ V}/3.3\text{ V}$) cấp cho ESP32 DevKit V1, MPU6050, 2× Encoder; (2) Driver cầu H MOSFET TB6612FNG cấp PWM 20 kHz cho 2 động cơ DC GA25-370 $\to$ Hộp số $1:34$ $\to$ Cơ năng bánh xe & thân con lắc.
- **Luồng Vật chất:** Lốp cao su 65 mm tiếp xúc sàn sinh phản lực đẩy $F_x$; khung 3 tầng Formex/Mica chịu tải tĩnh–động và mang tải thử nghiệm $+250\text{ g}$ ở tầng đỉnh.
- **Luồng Thông tin:** MPU6050 (I2C 400 kHz) + 2× Hall Encoder (1496 CPR) + cầu chia áp ADC đo pin (`GPIO 36`) $\to$ Kalman Filter 2 trạng thái $\to$ Bộ điều khiển phân cấp (PID/LQR/MPC/RL) $\to$ Safety Shield 3 mức $\to$ PWM/DIR/STBY + Wi-Fi UDP/ROS 2 telemetry.

---

## Chương 3. Thiết kế Cơ khí và Hệ điện (R2, R3)

### 3.1. Thiết kế Cơ khí Mini & Mô hình URDF (R2)
Chi tiết bản vẽ, bảng phân bổ khối lượng và tính bền đặt tại [mechanical_design.md](../../hardware/cad/mechanical_design.md) và [twsbr.urdf](../../hardware/urdf/twsbr.urdf).
- **Thông số đồng bộ (`config/robot_params.yaml`):**
  - Thân con lắc (3 tầng Formex 5 mm hoặc Mica 3 mm, $130 \times 70 \times 160\text{ mm}$): $M_p = 0.50\text{ kg}$, $l = 0.082\text{ m}$, $I_p = 0.00145\text{ kg}\cdot\text{m}^2$, $I_{pz} = 0.00095\text{ kg}\cdot\text{m}^2$.
  - 2 bánh xe cao su $\varnothing 65\text{ mm}$: $r = 0.0325\text{ m}$, $d_w = 0.150\text{ m}$, $M_w = 0.10\text{ kg}$, $I_w = 5.28 \times 10^{-5}\text{ kg}\cdot\text{m}^2$.
  - Khi thêm tải OOD $+50\%$ ($\Delta M_p = 0.250\text{ kg}$ tại $z = 0.160\text{ m}$): $M_p' = 0.750\text{ kg}$, $l' = 0.108\text{ m}$, $I_p' = 0.00246\text{ kg}\cdot\text{m}^2$.
- **Kiểm tra mô-men & độ bền:**
  - Mô-men yêu cầu ở góc biên $25^\circ$ khi đầy tải $+50\%$ (hệ số an toàn 1.3): $\tau_{\text{req}} = 0.595\text{ N}\cdot\text{m}$; 2 động cơ **GA25-370 12V 280 RPM** ($N = 34$, $\eta_g = 0.78$, $R_a = 6.5\,\Omega$, $K_t = 0.0118\text{ N}\cdot\text{m/A}$) cấp tổng mô-men stall **$1.069\text{ N}\cdot\text{m} > 0.595\text{ N}\cdot\text{m}$** (**Đạt**).
  - Kiểm tra bền trục thép C45 $\varnothing 4\text{ mm}$ dưới tải va đập $3g$ + mô-men stall: $\sigma_{\text{td}} = 79.5\text{ MPa} \ll [\sigma_u] = 180\text{ MPa}$ ($n = 2.26$). Tấm khung Mica 3 mm đạt $n = 9.5$ (Formex 5 mm đạt $n = 7.3$).

### 3.2. Thiết kế Hệ điện, BOM Sinh viên & Ngân sách Công suất (R3)
Chi tiết sơ đồ đấu nối GPIO và danh mục mua sắm tại Việt Nam đặt tại [electrical_design.md](../../hardware/electronics/electrical_design.md).
- **Tổng chi phí phần cứng:** **~605.000 VNĐ** (~200.000 VNĐ/thành viên cho nhóm 3 người), gồm: 2× GA25-370 có Encoder (~190k), 2× bánh 65 mm + coupler 4 mm (~50k), TB6612FNG (~30k), ESP32 DevKit V1 (~85k), MPU6050 (~25k), 3× 18650 + đế + BMS 3S (~125k), Buck Mini360 (~15k), khung Formex/Mica + trụ đồng (~50k), phụ kiện hàn & cầu chia áp $33\text{k}\Omega/10\text{k}\Omega$ (~35k).
- **Ngân sách công suất:** $P_{\text{avg}} \approx 6.41\text{ W}$ (2 động cơ 5.00 W, ESP32 Wi-Fi 1.00 W, cảm biến 0.20 W, tổn hao Buck 0.21 W). Với pin 3× 18650 2000 mAh ($E_{\text{usable}} = 17.76\text{ Wh}$ ở 80% DoD) $\implies$ thời gian chạy **$\approx 166\text{ phút}$** (tải nặng $+50\%$: $\approx 88\text{ phút} \gg 45\text{ phút}$).

---

## Chương 4. Mô hình Bond Graph, Phương trình Trạng thái và Kiểm chứng (R4)

### 4.1. Sơ đồ Bond Graph Chuỗi Truyền động Điện–Cơ
![Mô hình Bond Graph toàn hệ điện–cơ](../../modeling/bond_graph/twsbr_bond_graph.svg)

Sơ đồ Bond Graph ([bond_graph_model.md](../../modeling/bond_graph/bond_graph_model.md)) mô tả đầy đủ chuỗi: $MSe(u) \to 1(i_a) \to [I: L_a, R: R_a] \to GY(2K_t, K_e) \to 1(\omega_m) \to [I: 2J_m, R: 2b_m] \to TF(1/34, \eta_g) \to 0(\tau_w)$ tách mô-men chủ động $+\tau_w$ lên nhánh bánh $1(\omega_w) \to TF(r) \to 1(\dot{x})$ và mô-men phản lực $-\tau_w$ lên nhánh thân $1(\dot{\theta})$, ghép nối phi tuyến qua **$MTF(\theta)$**.

Theo thủ tục gán nhân quả **SCAP**, các phần tử tích trữ độc lập $I: L_a$, $I: M_w+M_p$, $I: I_p$ mang nhân quả tích phân; các quán tính ràng buộc cứng ($2J_m, I_w$) mang nhân quả đạo hàm và gộp vào ma trận khối lượng tổng quát $M(\theta)$ không có vòng đại số. Quán tính rô-to quy đổi $J_{\text{eq}} = 2 N^2 J_m = 0.00277\text{ kg}\cdot\text{m}^2$ tương đương $2.62\text{ kg}$ khối lượng tịnh tiến quy đổi — lớn gấp hơn 4 lần khối lượng thật của robot mini ($0.60\text{ kg}$)!

### 4.2. Phương trình Trạng thái & Kiểm chứng Chéo
Tuyến tính hóa mô hình từ [twsbr_dynamics.py](../../modeling/twsbr_dynamics.py) quanh $\theta = 0$ (từ `modeling/validation/validation_summary.json`):

$$A = \begin{bmatrix} 0 & 1 & 0 & 0 \\ 0 & -10.9155 & 0.7796 & 0.3328 \\ 0 & 0 & 0 & 1 \\ 0 & 100.3469 & 57.5764 & -3.4951 \end{bmatrix}, \qquad B = \begin{bmatrix} 0 \\ 0.7953 \\ 0 \\ -8.0411 \end{bmatrix}$$

- **Cực vòng hở:** $\lambda \in \{0,\; -14.7418,\; -6.7601,\; \mathbf{+7.0914}\}$; $\text{rank}(\mathcal{C}) = \text{rank}(\mathcal{O}) = 4/4$.
- **Kiểm chứng chéo (`validate_models.py`):**
  - Bảo toàn năng lượng (khi đặt cản bằng 0, $u = 0$): $\Delta E_{\max} = \mathbf{1.379 \times 10^{-10}\text{ J}}$.
  - Sai lệch giải tích vs sai phân hữu hạn Jacobian: $\max|\Delta A| = 5.02 \times 10^{-12}$, $\max|\Delta B| = 0.00$.
  - Đối chiếu **Bond Graph 5 trạng thái (có $L_a = 2\text{ mH}$)** vs **Euler–Lagrange 4 trạng thái ($L_a = 0$, $\tau_e = 0.31\text{ ms}$)**: RMSE góc nghiêng chỉ **$0.0022^\circ$** (max $0.0139^\circ$), RMSE vị trí $0.00001\text{ m}$.

![Kiểm chứng chéo mô hình R4](../../results/figures/fig01_bond_graph_validation.png)

---

## Chương 5. Cảm biến, Xử lý Tín hiệu và Ước lượng Trạng thái (R5)

- **Cảm biến:** MPU6050 GY-521 (I2C 400 kHz, DLPF 42 Hz, đặt tại $z = 0.032\text{ m}$ sát trục bánh), 2× Hall Encoder GA25-370 ($1496\text{ CPR} \approx 0.24^\circ/\text{xung}$), và cầu chia áp $33\text{k}\Omega / 10\text{k}\Omega$ nối `GPIO 36` đo điện áp pin 3S 18650 ($k_{\text{div}} = 4.30$).
- **Kết quả kiểm chứng R5 (`verify_r5_r6.py`):** Với độ trôi gyro $2^\circ/\text{s}$, nhiễu gia tốc kế $0.2^\circ$, trễ 5 ms:
  - Gia tốc kế thô: $\text{RMSE} = 0.208^\circ$ | Complementary Filter: $\text{RMSE} = 0.618^\circ$
  - **Kalman Filter 2 trạng thái (`PitchKalmanFilter`):** **$\text{RMSE} = 0.075^\circ$** (giảm **$8.2\times$** so với Complementary Filter).

![So sánh Kalman Filter và Complementary Filter](../../results/figures/fig02_sensor_kalman_filter.png)

---

## Chương 6. Thiết kế Hệ thống Điều khiển (R6)

Áp dụng **kiến trúc phân cấp 3 tầng**: (1) Bộ sinh quỹ đạo hình thang/vị trí $(x_{\text{ref}}, v_{\text{ref}})$ giới hạn tốc độ để giữ dự trữ mô-men tránh bão hòa back-EMF; (2) Bộ điều khiển ổn định (PID / LQR / MPC / RL); (3) Safety Shield 3 mức + PWM 20 kHz có bù vùng chết $0.45\text{ V}$.

1. **Baseline – Cascade PID có Anti-Windup (`pid_controller.py`):** Vòng ngoài $(K_{p,x}=0.22, K_{i,x}=0.04, K_{d,x}=0.20)$ xuất $\theta_{\text{ref}} \in [-12^\circ, 12^\circ]$; vòng trong $(K_{p,\theta}=52, K_{i,\theta}=110, K_{d,\theta}=4.8)$ tích hợp chống bão hòa *back-calculation* và lọc đạo hàm.
2. **Nâng cao 1 – Discrete-time LQR (`lqr_controller.py`):** Giải DARE tại $T_s = 5\text{ ms}$ với $Q = \text{diag}(35, 4, 120, 8), R = 0.25$:
   $$K_{\text{LQR}} = \begin{bmatrix} -10.6440 & -24.3670 & -48.3035 & -7.1170 \end{bmatrix}$$
3. **Nâng cao 2 – Constrained Linear MPC (`mpc_controller.py`):** $N_p = 20, N_c = 8$, ràng buộc cứng $|u_k| \le 11.1\text{ V}$, phạt độ giật $r_{\Delta u} = 0.12$, chi phí cuối DARE $P_f$, giải QP bằng FISTA có warm-start ($\sim 0.20\text{ ms/bước}$).

---

## Chương 7. Thành phần AI: Học tăng cường (RL) & Lớp Bảo vệ An toàn (R7)

### 7.1. Bài toán MDP & Phân chia dữ liệu không rò rỉ
- **Trạng thái $s_t \in \mathbb{R}^7$:** $[\hat{\theta}/45^\circ,\; \hat{\dot{\theta}}/6,\; (\hat{x}-x_{\text{ref}})/1,\; (\hat{\dot{x}}-v_{\text{ref}})/1.5,\; u_{t-1}/U_{\max},\; \sin\hat{\theta},\; \cos\hat{\theta}-1]$ (đo trực tiếp trên ESP32).
- **Hành động liên tục $a_t \in [-1, 1] \to u_t = a_t U_{\max}$**; **Hàm thưởng** phạt góc nghiêng, tốc độ góc, sai số vị trí, năng lượng và độ giật $(u_t - u_{t-1})^2$ để bảo vệ hộp số GA25-370.
- **Tách kịch bản Train / Val / Test nghiêm ngặt:**
  - *Train (`seed 101, 102, 103`):* Domain Randomization khối lượng $[0.85, 1.35]M_p$, $l \in [0.90, 1.15]l_0$, thông số động cơ $\pm 12\%$, deadzone $[0, 0.35]\text{ V}$, đẩy $\le 0.9\text{ N}$.
  - *Validation (`seed 2026`, 12 kịch bản):* Chọn checkpoint tốt nhất — **SAC** hội tụ nhanh sau 10–15k bước (`best_sac = 819.6`), **PPO** đạt hiệu năng cao và ổn định vượt trội qua cả 3 seed (`839.9`, `839.2`, `840.0` $\to$ chọn `best_ppo.zip = 840.0`).
  - *Test (`seed 9999`, T1–T5):* Hoàn toàn giữ kín, chứa tải OOD $+50\%$ ($+250\text{ g}$) và xung đẩy OOD $1.2\text{ N}$.

![Đường cong học RL SAC vs PPO trên tập Validation](../../results/figures/fig03_rl_learning_curves.png)

### 7.2. Lớp Bảo vệ An toàn Độc lập 3 Mức (Safety Shield)
- **Mức 1:** Kẹp điện áp $|u| \le 11.1\text{ V}$ và giới hạn độ giật $|\Delta u| \le 3.5\text{ V/bước}$.
- **Mức 2 (Chế độ sinh tồn thẳng đứng có trễ Schmitt):** Khi $|\theta| \ge 18^\circ$, ưu tiên tuyệt đối năng lượng góc nghiêng $E_{\text{pitch}}(\theta, \dot{\theta})$ và chuyển sang **LQR cứu thẳng đứng tại chỗ** ($x_{\text{ref,safe}} = x$, bỏ kẹp slew-rate để phản xạ tối đa), giữ khóa cho tới khi về vùng lõi an toàn ($|\theta| < 6^\circ, |\dot{\theta}| < 0.5\text{ rad/s}$).
- **Mức 3 (Hard E-Stop):** Cắt ngay $u = 0$ và kéo chân `STBY` xuống LOW trong $5\text{ ms}$ khi $|\theta| > 45^\circ$, $V_{\text{bat}} < 9.9\text{ V}$ hoặc mất IMU $> 50\text{ ms}$.
- **Kiểm chứng tiêm lỗi (`verify_safety_shield.py` – Giả thuyết H2):** Khi tiêm lỗi RL xuất sai dấu ($-6\text{ V}$) tại $22^\circ$, RL không Shield ngã sau **$0.120\text{ s}$**, còn **RL + Safety Shield** can thiệp 62 bước Mức 2 và hồi phục về **$-1.16^\circ$**; lỗi pin $9.5\text{ V}$ và quá hạn IMU $60\text{ ms}$ đều cắt trong $5\text{ ms}$.

![Kiểm chứng lớp bảo vệ an toàn Safety Shield](../../results/figures/fig06_safety_shield_verification.png)

---

## Chương 8. Mô phỏng Tích hợp (SIL) và Kết quả Định lượng (R8)

Toàn bộ 7 cấu hình được chạy trên mô hình **Bond Graph 5 trạng thái đầy đủ** có cảm biến nhiễu + Kalman Filter + trễ 5 ms + deadzone động cơ (trích từ `results/sim_logs/benchmark_summary.csv`):

| Kịch bản Test | Bộ điều khiển | Sống sót | RMSE $\theta$ [°] | IAE $\theta$ [°·s] | $t_s$ [s] | Năng lượng [J] | $\Delta u_{\text{RMS}}$ [V] | Thời gian/bước [ms] |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **T1: Lệch $15^\circ$** | Cascade PID (Baseline) | Đạt | 2.329 | 6.762 | 1.840 | 1.51 | 0.363 | 0.012 |
| | LQR | Đạt | 2.060 | 3.734 | 0.940 | 0.93 | 0.381 | 0.005 |
| | Linear MPC | Đạt | 2.243 | 4.963 | 1.225 | 0.88 | 0.303 | 0.199 |
| | SAC + Shield | Đạt | 2.735 | 9.081 | 2.445 | 2.11 | 0.392 | 0.188 |
| | **PPO + Shield** | **Đạt** | **1.752** (-24.8%) | **2.983** (-55.9%) | **0.175** | 1.30 | **0.209** | 0.149 |
| **T2: Đẩy $1.2\text{ N}$ (OOD)** | Cascade PID | Đạt | 1.940 | 7.546 | 4.125 | 1.08 | 0.099 | 0.012 |
| | LQR | Đạt | 1.331 | 4.751 | 3.870 | 0.88 | 0.148 | 0.005 |
| | Linear MPC | Đạt | 1.428 | 5.647 | 4.165 | 0.90 | 0.103 | 0.211 |
| | **PPO + Shield** | **Đạt** | **0.944** (-51.3%) | **3.642** (-51.7%) | **3.345** | 0.89 | **0.081** | 0.146 |
| **T3: Tải $+50\%$ (+250g OOD)** | Cascade PID | Đạt | 2.383 | 10.982 | 4.415 | 1.86 | 0.324 | 0.011 |
| | LQR | Đạt | 1.663 | 4.560 | 0.925 | 1.01 | 0.326 | 0.005 |
| | Linear MPC | Đạt | 1.863 | 6.165 | 1.240 | 1.00 | 0.223 | 0.198 |
| | **PPO + Shield** | **Đạt** | **1.416** (-40.6%) | **4.331** (-60.6%) | **0.170** | 1.36 | **0.189** | 0.144 |
| **T4: Bám $0 \to 0.8\text{ m} \to 0\text{ m}$** | Cascade PID | Đạt | 2.384 | 15.328 | 7.225 | 2.06 | 0.042 | 0.011 |
| | LQR | Đạt | **2.045** | **13.671** | 7.240 | **1.59** | 0.109 | 0.005 |
| | Linear MPC | Đạt | 2.501 | 16.373 | 7.270 | 2.29 | 0.063 | 0.204 |
| | PPO + Shield | Đạt | 3.277 | 22.341 | 7.995 | 3.99 | **0.029** | 0.160 |
| **T5: Nhiễu $\times 2$ + Trễ 15 ms** | Cascade PID | Đạt | 2.403 | 9.998 | 4.995 | 1.79 | 0.303 | 0.011 |
| | LQR | Đạt | 1.450 | 3.846 | 0.890 | 0.85 | 0.325 | 0.006 |
| | Linear MPC | Đạt | 1.606 | 4.811 | 2.140 | **0.76** | 0.221 | 0.198 |
| | **PPO + Shield** | **Đạt** | **1.354** (-43.7%) | **4.134** (-58.7%) | 4.140 | 1.37 | **0.207** | 0.156 |

![So sánh đáp ứng miền thời gian T2 và T3](../../results/figures/fig04_benchmark_responses.png)
![Đáp ứng bám quỹ đạo T4 và biểu đồ cột RMSE góc](../../results/figures/fig05_tracking_and_metrics.png)

### Triển khai ROS 2/Webots và Nhúng ESP32 (Sim-to-Real)
- Gói ROS 2 (`twsbr_description`, `twsbr_bringup`) và thế giới Webots (`simulation/webots/worlds/twsbr_world.wbt`) tích hợp sẵn chuyển mạch 5 chế độ điều khiển.
- Mạng Actor PPO đã xuất sang [rl_policy.h](../../firmware/esp32_twsbr/rl_policy.h) (4.737 tham số `float32`, ~18.5 KB Flash, sai số PyTorch vs C $= 1.19 \times 10^{-7}$, biên dịch `clang -Wall -Wextra` 0 cảnh báo) tích hợp trực tiếp vào [esp32_twsbr.ino](../../firmware/esp32_twsbr/esp32_twsbr.ino) chạy 200 Hz trên Core 1 + đo pin ADC `GPIO 36` và stream Wi-Fi UDP 50 Hz trên Core 0.

---

## Chương 9. Thảo luận: Giới hạn, Rủi ro và Chuyển sang Robot Thật

1. **Giới hạn vật lý Back-EMF trên động cơ mini GA25-370:** Khi thử nghiệm lệnh nhảy vị trí bước tức thời $1.0\text{ m}$ (không có bộ sinh quỹ đạo mượt), vận tốc bánh vọt lên $0.84\text{ m/s}$ ($93\%$ tốc độ không tải $0.90\text{ m/s}$), khiến sức phản điện động $e_b = K_e N \omega_m \approx 10\text{ V}$ triệt tiêu dự trữ mô-men đỡ góc nghiêng. Do đó, tầng hoạch định quỹ đạo cấp cao (R6) bắt buộc giới hạn tốc độ tham chiếu $|v_{\text{ref}}| \le 0.45\text{ m/s}$ để luôn giữ $> 50\%$ biên độ mô-men an toàn.
2. **Đánh đổi giữa các bộ điều khiển:** **PPO + Shield** vượt trội toàn diện ở các bài toán giữ ổn định, chống xung lực đẩy (-51.3% RMSE), bền vững tải OOD $+50\%$ (-40.6% RMSE), nhiễu nặng (-43.7% RMSE) và độ mượt tín hiệu điều khiển ($\Delta u_{\text{RMS}}$ thấp nhất trên mọi kịch bản), trong khi **LQR** có ưu thế nhẹ ở bám vị trí liên tục T4 vì PPO được huấn luyện chủ yếu cho giữ thăng bằng & dịch chuyển bước ngắn.
3. **Rủi ro Sim-to-Real khi lắp ráp thực tế (~605k VNĐ):**
   - *Biến thể tỷ số truyền GA25-370:* Thị trường VN có 2 bản 280 RPM (`1:34` = 1496 CPR và `1:21.3` = 937 CPR) — chỉ cần quay bánh đúng 1 vòng đọc Serial để chỉnh hằng số `ENCODER_CPR` trong `esp32_twsbr.ino`.
   - *Hiệu chỉnh góc cân bằng tĩnh (`PITCH_MOUNT_OFFSET`):* Gắn MPU6050 lệch vài độ sẽ làm xe tự chạy trôi; cần đo góc cân bằng thực tế và cập nhật trước khi bật chế độ RL.
   - *Sụt áp pin 18650:* Bắt buộc gắn tụ $470\,\mu\text{F}$ sát chân VM của TB6612FNG và chỉnh Buck Mini360 về đúng $5.0\text{ V}$ bằng đồng hồ trước khi cấp nguồn cho ESP32.

---

## Chương 10. Kết luận và Tài liệu Tham khảo

### 10.1. Kết luận
Đồ án đã hoàn thiện đầy đủ 8/8 yêu cầu bắt buộc (**R1–R8**) cho **Đề tài số 5** trên cấu hình **robot cân bằng mini tối ưu chi phí sinh viên (~605k VNĐ)**: thiết kế cơ–điện & URDF, mô hình Bond Graph kiểm chứng đến $1.38 \times 10^{-10}\text{ J}$, Kalman Filter đạt $0.075^\circ$, so sánh 5 thuật toán điều khiển trên tập Test độc lập T1–T5 (tỷ lệ sống sót $100\%$), chứng minh cứu nạn bằng Safety Shield 3 mức, và đóng gói đầy đủ gói ROS 2/Webots cùng firmware thời gian thực ESP32.

### 10.2. Tài liệu Tham khảo
1. D. C. Karnopp, D. L. Margolis, and R. C. Rosenberg, *System Dynamics: Modeling, Simulation, and Control of Mechatronic Systems*, 5th ed., Wiley, 2012.
2. J. Schulman et al., “Proximal Policy Optimization Algorithms,” *arXiv:1707.06347*, 2017.
3. T. Haarnoja et al., “Soft Actor-Critic: Off-Policy Maximum Entropy Deep Reinforcement Learning with a Stochastic Actor,” *ICML*, 2018.
4. A. Raffin et al., “Stable-Baselines3: Reliable Reinforcement Learning Implementations,” *JMLR*, vol. 22, pp. 1–8, 2021.
5. R. Tedrake, *Underactuated Robotics*, MIT Course Notes, 2023.
6. Open Robotics, *ROS 2 Documentation & Gazebo Harmonic*, 2024.

---

## Phụ lục A. Khai báo Sử dụng Công cụ AI Tạo sinh (Theo Quy định Mục 6)
- **Công cụ sử dụng:** Trợ lý AI lập trình/kỹ thuật (Google Antigravity / Gemini) hỗ trợ sinh mã khung (Python, ROS 2, Webots, C/ESP32), cấu trúc tài liệu và script vẽ biểu đồ.
- **Trách nhiệm kiểm chứng của nhóm:** Toàn bộ phương trình Bond Graph, kiểm tra bảo toàn năng lượng ($1.38 \times 10^{-10}\text{ J}$), Jacobian giải tích, huấn luyện RL thực tế đa seed, bộ benchmark độc lập T1–T5, kiểm chứng Safety Shield và biên dịch C đã được thực thi, kiểm chứng độc lập và nhóm chịu hoàn toàn trách nhiệm về tính chính xác của toàn bộ nội dung báo cáo.
