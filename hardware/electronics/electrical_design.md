# Thiết kế Hệ điện, Nguồn & BOM Sinh viên (R3) – Robot Mini ESP32 (~605k VNĐ)

## 1. Sơ đồ Khối Hệ điện

```mermaid
flowchart TB
    BAT["Pin 3x 18650 (11.1V, 2000mAh) + BMS 3S"] --> SW["Công tắc nguồn tổng"]
    SW --> DIV["Cầu chia áp 33kΩ + 10kΩ -> GPIO 36 (ADC)"]
    SW --> CAP["Tụ lọc 470uF/25V (chống sụt áp)"]
    CAP --> VM["VM (11.1V) -> Driver TB6612FNG"]
    CAP --> BUCK["Mạch hạ áp Mini360 (11.1V -> 5.0V)"]
    BUCK --> ESP["ESP32 DevKit V1 (5V VIN -> 3.3V nội)"]
    ESP -->|"I2C 400kHz"| IMU["MPU6050 (GY-521)"]
    ESP -->|"3.3V + ISR"| ENC["2x Encoder Hall trên GA25-370 (1496 CPR)"]
    ESP -->|"GPIO 2 / 23"| UI["LED + Buzzer + Nút chuyển Mode (GPIO 4)"]
    ESP -->|"PWM 20kHz + AIN/BIN + STBY"| VM
    VM --> M1["Động cơ trái GA25-370 (12V 280RPM)"]
    VM --> M2["Động cơ phải GA25-370 (12V 280RPM)"]
    ESP <-->|"UART 115200 / Wi-Fi UDP"| PC["PC / ROS 2 / Telemetry Logger"]
```

---

## 2. Bảng Linh kiện (BOM) Tối ưu Chi phí Sinh viên tại Việt Nam

| STT | Linh kiện (dễ mua tại Shopee / Nshop / Hshop / LinhKienDienTu) | SL | Giá ước tính (VNĐ) | Vai trò |
| :-: | :--- | :-: | :-: | :--- |
| 1 | Động cơ DC giảm tốc **GA25-370 12V 280–300 RPM có Encoder** + 2 gá chữ L 25 mm | 2 | ~190.000 | Chấp hành chính ($GY + TF$ trong R4) |
| 2 | Bánh xe cao su $\varnothing 65\text{ mm}$ + Khớp nối đồng trục 4 mm (Coupler 4 mm) | 2 | ~50.000 | Truyền lực ma sát xuống mặt sàn (R2) |
| 3 | Module Driver cầu H MOSFET **TB6612FNG** | 1 | ~30.000 | Driver 2 kênh, sụt áp thấp, có chân `STBY` E-Stop |
| 4 | Vi điều khiển **ESP32 DevKit V1 (30 pin)** | 1 | ~85.000 | Điều khiển 200 Hz, Kalman + RL `rl_policy.h` + Wi-Fi |
| 5 | Cảm biến IMU **MPU6050 (GY-521)** | 1 | ~25.000 | Đo góc & tốc độ góc nghiêng $\theta, \dot{\theta}$ (R5) |
| 6 | **3× Cell pin 18650** (2000 mAh xả 10A) + Đế 3 cell + BMS/Sạc 3S | 1 bộ | ~125.000 | Nguồn 11.1V danh định, cắt an toàn ở 9.9V |
| 7 | Mạch hạ áp Buck **Mini360** (12V → 5V) | 1 | ~15.000 | Tách nguồn sạch 5V cho ESP32 |
| 8 | Khung mini 3 tầng (Formex 5 mm / Mica 3 mm) + trụ đồng M3 + ốc | 1 bộ | ~50.000 | Kết cấu cơ khí $130 \times 70 \times 160\text{ mm}$ |
| 9 | Mạch đục lỗ 5×7 cm, dây Dupont, tụ $470\,\mu\text{F}/25\text{V}$, công tắc, 1 nút nhấn, 1 buzzer, **2 điện trở $33\text{k}\Omega + 10\text{k}\Omega$** | 1 bộ | ~35.000 | Hàn mạch gọn + cầu chia áp đo điện áp pin bằng ADC |
| | **Tổng chi phí phần cứng** | | **~605.000 VNĐ** | **~200.000 VNĐ / thành viên (nhóm 3 người)** |

---

## 3. Ngân sách Công suất & Thời gian Hoạt động Pin

| Tải tiêu thụ | Điện áp [V] | Dòng trung bình [A] | Dòng đỉnh [A] | Công suất TB [W] |
| :--- | :---: | :---: | :---: | :---: |
| 2× Động cơ GA25-370 (cân bằng & di chuyển nhẹ) | 11.1 | 0.45 | 3.40 (stall 2 motor) | 5.00 |
| ESP32 DevKit V1 (có bật Wi-Fi UDP) | 5.0 | 0.20 | 0.35 | 1.00 |
| MPU6050 + 2× Hall Encoder + TB6612 logic + Buzzer | 3.3 / 5.0 | 0.05 | 0.08 | 0.20 |
| Tổn hao mạch Buck Mini360 ($\eta \approx 85\%$) | — | — | — | 0.21 |
| **Tổng cộng toàn hệ thống** | **11.1 V** | **~0.58 A (quy về pin 11.1V)** | **~3.70 A** | **~6.41 W** |

- **Năng lượng khả dụng pin 3× 18650 (2000 mAh, dùng 80% để giữ $\ge 9.9\text{ V}$):**
  $$E_{\text{usable}} = 0.80 \times 11.1\text{ V} \times 2.0\text{ Ah} = 17.76\text{ Wh}$$
- **Thời gian hoạt động ước tính:**
  $$T_{\text{run}} = \frac{17.76}{6.41} \approx 2.77\text{ giờ} \approx \mathbf{166\text{ phút}}$$
  *(Ngay cả khi mang tải nặng $+50\%$ hoạt động liên tục với $P \approx 12\text{ W}$, thời gian vẫn đạt $\approx 88\text{ phút} \gg 45\text{ phút}$ — **Đạt Q6**).*

---

## 4. Mạch Đo Điện áp Pin Bằng Cầu Chia áp (Thay thế INA219)
- Nối `V_BAT (11.1V – 12.6V)` → Điện trở $R_1 = 33\text{ k}\Omega$ → điểm giữa nối vào **`GPIO 36` (ADC1_CH0)** → Điện trở $R_2 = 10\text{ k}\Omega$ → `GND`.
- Hệ số chia áp: $k_{\text{div}} = \frac{R_1 + R_2}{R_2} = \frac{43}{10} = 4.30$.
- Ở pin đầy $12.6\text{ V}$: $V_{\text{ADC}} = 12.6 / 4.30 = 2.93\text{ V} < 3.3\text{ V}$ (tuyệt đối an toàn cho chân ADC ESP32!).

---

## 5. Bảng Đấu nối Chân ESP32 DevKit V1 (Khớp 1-1 với `esp32_twsbr.ino`)

| Chức năng | Chân ESP32 (GPIO) | Kết nối tới | Ghi chú |
| :--- | :---: | :--- | :--- |
| **I2C Bus (400 kHz)** | `GPIO 21` (SDA), `GPIO 22` (SCL) | MPU6050 (`0x68`) | Cấp 3.3V cho GY-521 (hoặc 5V nếu có LDO trên board) |
| **Motor Trái (TB6612FNG)** | `GPIO 25` (PWMA), `GPIO 26` (AIN1), `GPIO 27` (AIN2) | Kênh A TB6612FNG | LEDC PWM 20 kHz, 10-bit |
| **Motor Phải (TB6612FNG)** | `GPIO 14` (PWMB), `GPIO 18` (BIN1), `GPIO 13` (BIN2) | Kênh B TB6612FNG | Dùng `GPIO 18` thay cho strapping pin `GPIO 12` để boot an toàn |
| **Driver Enable (Safety)** | `GPIO 33` (STBY) | Chân `STBY` TB6612FNG | Kéo LOW tức thời khi Safety Shield kích E-Stop |
| **Encoder Trái (A/B)** | `GPIO 34` (A), `GPIO 35` (B) | Encoder Motor Trái | Chân input-only (thêm trở kéo lên $10\text{ k}\Omega$ nếu cần) |
| **Encoder Phải (A/B)** | `GPIO 32` (A), `GPIO 19` (B) | Encoder Motor Phải | Ngắt vuông pha |
| **Đo điện áp pin (ADC)** | `GPIO 36` (VP / ADC1_CH0) | Điểm giữa cầu chia áp $33\text{k}\Omega / 10\text{k}\Omega$ | Bảo vệ cắt pin yếu $< 9.9\text{ V}$ |
| **UI & An toàn** | `GPIO 4` (Nút Mode), `GPIO 2` (LED), `GPIO 23` (Buzzer) | Nút nhấn / Đèn / Còi | Chuyển PID / LQR / RL+Shield (tránh strapping pin `GPIO 15`) |
| **Giao tiếp PC** | `UART0` (USB) + **Wi-Fi UDP (5005)** | PC / ROS 2 / `udp_logger.py` | Telemetry 50 Hz |
