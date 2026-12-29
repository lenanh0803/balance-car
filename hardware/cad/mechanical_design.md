# Thiết kế Cơ khí (R2) – Robot Cân bằng Hai bánh Mini (Bản Sinh viên ~605k VNĐ)

## 1. Cấu hình Động học & Hệ tọa độ
Robot thuộc cấu hình **con lắc ngược trên xe hai bánh dẫn động vi sai (*Mini Two-Wheeled Inverted Pendulum*)** với kích thước nhỏ gọn **$130 \times 70 \times 160\text{ mm}$**, khối lượng không tải **$0.60\text{ kg}$**:
- $x$ [m]: vị trí tịnh tiến tâm trục bánh ($x = r \cdot \frac{\phi_L + \phi_R}{2}$, với $r = 0.0325\text{ m}$).
- $\theta$ [rad]: góc nghiêng thân robot so với phương thẳng đứng hướng lên ($\theta > 0$ nghiêng về trước).
- $\psi$ [rad]: góc quay phương (*yaw*, $\psi = \frac{r}{d_w}(\phi_R - \phi_L)$, khoảng cách 2 tâm bánh $d_w = 0.150\text{ m}$).

---

## 2. Kích thước chính & Bảng Phân bổ Khối lượng – Quán tính

Kết cấu gồm **3 tầng tấm Formex 5 mm (hoặc Mica 3 mm)** kích thước $130 \times 70\text{ mm}$ ghép bằng 8 trụ đồng M3 (tổng chiều cao $H = 160\text{ mm}$):
- **Tầng 1 ($z = 0.020\text{ m}$, ngang trục bánh):** 2 động cơ **GA25-370** + 2 gá chữ L 25 mm + driver **TB6612FNG** + mạch hạ áp **Mini360** + tụ $470\,\mu\text{F}$.
- **Tầng 2 ($z = 0.075\text{ m}$):** Vi điều khiển **ESP32 DevKit V1** + mạch đục lỗ cầu chia áp; cảm biến **MPU6050 (GY-521)** đặt gần trục bánh ($z \approx 0.032\text{ m}$) để giảm gia tốc ly tâm giả.
- **Tầng 3 ($z = 0.135\text{ m}$):** Khối **3× cell pin 18650** (đặt ở tầng trên nâng trọng tâm lên $l = 0.082\text{ m}$, tần số dao động riêng $\omega_n = \sqrt{g/l} \approx 10.94\text{ rad/s}$) + vị trí đặt **tải thử nghiệm $+250\text{ g}$ ($+50\%$ thân)** ở đỉnh ($z = 0.160\text{ m}$).

| Thành phần | SL | Khối lượng [kg] | Cao độ $z_i$ [m] | Ghi chú |
| :--- | :---: | :---: | :---: | :--- |
| 2× Động cơ GA25-370 12V 280 RPM + 2 gá chữ L | 2 | 0.170 | 0.005 | Hộp số kim loại $N = 34$, encoder 11 PPR |
| Khối pin 3× 18650 + Đế 3 cell + BMS 3S | 1 bộ | 0.155 | 0.145 | Nguồn 11.1V danh định (12.6V đầy) |
| ESP32 DevKit V1 + TB6612FNG + MPU6050 + Mini360 + mạch hàn | 1 bộ | 0.090 | 0.075 | Nhỏ gọn, tối ưu chi phí |
| 3× Tấm khung Formex 5 mm / Mica 3 mm + trụ đồng M3 + ốc | 1 bộ | 0.085 | 0.085 | Dễ gia công thủ công/laser |
| **Tổng thân con lắc ($M_p$)** | | **0.500 kg** | **$l = 0.082\text{ m}$** | **$I_p$ (quanh CoM) = $0.00145\text{ kg}\cdot\text{m}^2$** |
| 2× Bánh xe cao su $\varnothing 65\text{ mm}$ + khớp nối đồng 4 mm ($M_w$) | 2 | **0.100 kg** | $0.000\text{ m}$ | $I_w = 2 \times 2.64\times 10^{-5} = 5.28\times 10^{-5}\text{ kg}\cdot\text{m}^2$ |
| **Tổng toàn robot không tải ($M_{\text{total}}$)** | | **0.600 kg** | | |
| *Trường hợp tăng tải $+50\%$ thân ($\Delta M_p = 0.250\text{ kg}$ tại $z = 0.160\text{ m}$)* | | *$M_p' = 0.750\text{ kg}$* | *$l' = 0.108\text{ m}$* | *$I_p' = 0.00246\text{ kg}\cdot\text{m}^2$* |

---

## 3. Tính Chọn Hộp số & Mô-men Yêu cầu

1. **Mô-men trọng lực cực đại** ở góc biên $\theta_{\max} = 25^\circ$ khi mang thêm tải $+50\%$ ($M_p' = 0.750\text{ kg}, l' = 0.108\text{ m}$):
   $$\tau_g = M_p' g l' \sin(25^\circ) = 0.750 \times 9.81 \times 0.108 \times 0.4226 = 0.336\text{ N}\cdot\text{m}$$
2. **Mô-men gia tốc hồi phục** ($\ddot{\theta} \approx 10\text{ rad/s}^2$, $a_x \approx 1.2\text{ m/s}^2$):
   $$\tau_{\text{acc}} \approx I_p'\ddot{\theta} + M_p' l' a_x = 0.00246 \times 10 + 0.75 \times 0.108 \times 1.2 \approx 0.122\text{ N}\cdot\text{m}$$
3. **Tổng mô-men yêu cầu trên 2 bánh (hệ số an toàn $\text{FS} = 1.3$):**
   $$\tau_{\text{req}} = 1.3 \times (0.336 + 0.122) = 0.595\text{ N}\cdot\text{m} \implies 0.298\text{ N}\cdot\text{m/motor}$$
4. **Kiểm tra động cơ đã chọn (2× GA25-370 12V 280 RPM, $N = 34$, $\eta_g = 0.78$, $R_a = 6.5\,\Omega$, $K_t = 0.0118\text{ N}\cdot\text{m/A}$):**
   - Mô-men stall 1 động cơ ở $11.1\text{ V}$:
     $$\tau_{w,\text{stall}} = \eta_g N K_t \frac{U_{\max}}{R_a} = 0.78 \times 34 \times 0.0118 \times \frac{11.1}{6.5} = \mathbf{0.534\text{ N}\cdot\text{m/motor}}$$
   - Tổng 2 động cơ: **$1.069\text{ N}\cdot\text{m} > 0.595\text{ N}\cdot\text{m}$** (**Đạt**, dư lực ~1.8× ngay cả khi tăng tải $+50\%$!).
   - Vận tốc tịnh tiến cực đại: $v_{\max} = r \cdot \omega_{w,\max} \approx 0.0325 \times 27.7 = \mathbf{0.90\text{ m/s}} > 0.5\text{ m/s}$ (**Đạt Q4**).

---

## 4. Kiểm tra Bền Sơ bộ (Trục 4 mm & Tấm khung)

1. **Trục đầu ra động cơ GA25-370 ($\varnothing d = 4\text{ mm}$, thép C45 $[\sigma_u] = 180\text{ MPa}$):**
   - Lực hướng kính khi đầy tải + hệ số va đập $k_d = 3$: $F_r = 3 \times \frac{0.85 \times 9.81}{2} = 12.51\text{ N}$; tay đòn $a = 15\text{ mm} \implies M_u = 0.188\text{ N}\cdot\text{m}$.
   - Mô-men xoắn stall $T = 0.534\text{ N}\cdot\text{m} \implies M_{\text{td}} = \sqrt{0.188^2 + 0.75 \times 0.534^2} = 0.499\text{ N}\cdot\text{m}$.
   - Mô-men chống uốn $W_u = \frac{\pi d^3}{32} = 6.28 \times 10^{-9}\text{ m}^3 \implies \sigma_{\text{td}} = \frac{0.499}{6.28 \times 10^{-9}} \approx \mathbf{79.5\text{ MPa}} \ll 180\text{ MPa}$ (**Hệ số an toàn $n = 2.26$ – Đạt!**).
2. **Tấm khung tầng 1 (Mica 3 mm hoặc Formex 5 mm, nhịp $130\text{ mm}$, rộng $70\text{ mm}$):**
   - Tải uốn động $F = 3 \times 0.75 \times 9.81 = 22.1\text{ N} \implies M_{\max} = \frac{FL}{4} = 0.718\text{ N}\cdot\text{m}$.
   - Với Mica 3 mm ($W = \frac{0.07 \times 0.003^2}{6} = 1.05\times 10^{-7}\text{ m}^3$): $\sigma_u = 6.8\text{ MPa} \ll 65\text{ MPa}$ (**$n = 9.5$ – Đạt!**).
   - Với Formex 5 mm ($W = 2.92\times 10^{-7}\text{ m}^3$, $[\sigma] \approx 18\text{ MPa}$): $\sigma_u = 2.46\text{ MPa} \ll 18\text{ MPa}$ (**$n = 7.3$ – Đạt!**).

---

## 5. Mô hình URDF & Webots
- File URDF: `hardware/urdf/twsbr.urdf` (đồng bộ với `ros2_ws/src/twsbr_description/urdf/twsbr.urdf`).
- File Webots 3D: `simulation/webots/worlds/twsbr_world.wbt`.
