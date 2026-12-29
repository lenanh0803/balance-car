# Hướng dẫn Mua Linh kiện (BOM ~605k VNĐ) & Đấu nối Phần cứng Chi tiết
> **Khớp 100% với code:** `firmware/esp32_twsbr/esp32_twsbr.ino` (đã tránh toàn bộ strapping pin `GPIO 12`, `GPIO 15` và hỗ trợ giải mã encoder 4×)

---

## 1. Danh sách Linh kiện Cần mua (Bản Sinh viên ~605.000 VNĐ / ~200k mỗi người)

Tất cả linh kiện đều bán sẵn trên **Shopee, Nshop, Hshop, LinhKienDienTu, BanLinhKien**:

| STT | Tên & Từ khóa tìm mua | SL | Giá dự kiến (VNĐ) | Lưu ý bắt buộc khi đặt hàng |
| :-: | :--- | :-: | :-: | :--- |
| 1 | **Động cơ DC giảm tốc GA25-370 12V 280 RPM có Encoder** | 2 | ~180.000 | Chọn loại **có sẵn dây nối 6 pin**; kiểm tra tỷ số truyền shop ghi (`1:34` $\to$ giữ nguyên `ENCODER_CPR 1496.0f`; `1:21.3` $\to$ đổi thành `937.0f`). |
| 2 | **Giá đỡ động cơ chữ L 25 mm (gá GA25)** | 2 | ~15.000 | Mua kèm ốc M3 bắt vào mặt bích động cơ. |
| 3 | **Bánh xe cao su $\varnothing 65\text{ mm}$ + Khớp nối đồng trục 4 mm (Coupler 4 mm)** | 2 | ~50.000 | Trục GA25-370 là **trục D 4 mm** $\to$ bắt buộc mua khớp nối **lỗ 4 mm**! |
| 4 | **Driver động cơ TB6612FNG (module đỏ 2 kênh)** | 1 | ~30.000 | Nhỏ gọn, MOSFET không sụt áp (tốt hơn L298N rất nhiều). |
| 5 | **ESP32 DevKit V1 (30 pin, chip CP2102 hoặc CH340)** | 1 | ~85.000 | Kèm cáp Micro-USB truyền dữ liệu (không dùng cáp chỉ sạc). |
| 6 | **Cảm biến IMU MPU6050 (module GY-521)** | 1 | ~25.000 | Nhớ hàn thẳng hàng rào chân, gắn phẳng gần trục bánh xe. |
| 7 | **3× Cell pin 18650 (2000–2500 mAh, dòng xả $\ge 10\text{ A}$)** | 3 | ~75.000 | Chọn pin xả cao (Lishen/Samsung/Sony tháo khối), **không mua pin siêu nhẹ 10k ghi ảo 9900mAh** vì tụt áp ngay! |
| 8 | **Đế pin 3 cell 18650 nối tiếp + Mạch BMS 3S 20A + Sạc 12.6V 1A–2A** | 1 bộ | ~50.000 | Ra điện áp **11.1V danh định** (12.6V đầy). |
| 9 | **Mạch hạ áp Buck Mini360 (hoặc LM2596) 12V → 5V** | 1 | ~15.000 | **BẮT BUỘC chỉnh biến trở về đúng 5.0V bằng đồng hồ trước khi nối ESP32!** |
| 10 | **Khung 3 tầng mini ($13 \times 7\text{ cm}$):** Tấm **Formex 5 mm** (hoặc Mica 3 mm) + 8 trụ đồng M3 dài 5–6 cm + ốc M3 | 1 bộ | ~50.000 | Formex 5 mm cắt bằng dao rọc giấy rất nhanh, nhẹ và rẻ. |
| 11 | **Phụ kiện mạch:** Mạch đục lỗ 5×7 cm, dây Dupont, **1 tụ hóa $470\,\mu\text{F}/25\text{V}$**, 1 công tắc gạt, 1 nút nhấn, 1 còi buzzer 3.3V–5V, **1 trở $33\text{k}\Omega$ + 1 trở $10\text{k}\Omega$** | 1 bộ | ~35.000 | 2 điện trở dùng làm cầu chia áp đo điện áp pin vào `GPIO 36`. |
| | **TỔNG CHI PHÍ DỰ KIẾN** | | **~610.000 VNĐ** | **~203.000 VNĐ / người (nhóm 3 người)** |

---

## 2. Sơ đồ Đấu nối Từng Chân (Khớp 100% với `esp32_twsbr.ino`)

![Sơ đồ đấu nối phần cứng trực quan ESP32](esp32_wiring_diagram.png)

### A. Khối Nguồn (Đấu trước & đo kiểm bằng đồng hồ trước khi cắm ESP32!)
```text
[Pin 3x 18650 (11.1V - 12.6V)]
   ├── (+) ──► [Công tắc nguồn] ──► Điểm VBAT+
   │                                  ├──► Chân VM của TB6612FNG
   │                                  ├──► Chân (+) Tụ hóa 470uF/25V (đặt sát TB6612FNG)
   │                                  ├──► Chân IN+ của mạch Buck Mini360
   │                                  └──► Điện trở 33kΩ ──┬──► ESP32 GPIO 36 (VP)
   │                                                       └── Điện trở 10kΩ ──► GND
   └── (-) ──► GND chung toàn mạch (nối chung GND pin, Mini360, TB6612, ESP32, MPU6050, Encoder!)

[Mạch Buck Mini360 (đã chỉnh đúng 5.0V)]
   ├── OUT+ (5.0V) ──► ESP32 chân VIN (5V)
   └── OUT- (GND)  ──► ESP32 chân GND

[Nguồn 3.3V xuất ra từ ESP32 chân 3V3]
   ├──► TB6612FNG chân VCC (logic)
   ├──► MPU6050 chân VCC
   ├──► Encoder Motor Trái chân VCC (3.3V để tín hiệu A/B an toàn tuyệt đối cho ESP32!)
   └──► Encoder Motor Phải chân VCC (3.3V)
```

---

### B. Bảng Đấu dây Tín hiệu (ESP32 DevKit V1 30-pin)

| Mô-đun | Chân mô-đun | Nối vào chân ESP32 | Chức năng trong `esp32_twsbr.ino` |
| :--- | :---: | :---: | :--- |
| **MPU6050 (GY-521)** | `VCC` | `3V3` | Nguồn 3.3V |
| | `GND` | `GND` | Mass chung |
| | `SDA` | **`GPIO 21`** | I2C Data (400 kHz) |
| | `SCL` | **`GPIO 22`** | I2C Clock (400 kHz) |
| **TB6612FNG (Motor Trái)** | `PWMA` | **`GPIO 25`** | PWM 20 kHz kênh A (`PIN_PWMA`) |
| | `AIN1` | **`GPIO 26`** | Chiều quay trái 1 (`PIN_AIN1`) |
| | `AIN2` | **`GPIO 27`** | Chiều quay trái 2 (`PIN_AIN2`) |
| | `AO1`, `AO2` | 2 dây động cơ Trái (`M1, M2`) | Cấp áp động cơ trái |
| **TB6612FNG (Motor Phải)** | `PWMB` | **`GPIO 14`** | PWM 20 kHz kênh B (`PIN_PWMB`) |
| | `BIN1` | **`GPIO 18`** | Chiều quay phải 1 (`PIN_BIN1` – tránh GPIO 12) |
| | `BIN2` | **`GPIO 13`** | Chiều quay phải 2 (`PIN_BIN2`) |
| | `BO1`, `BO2` | 2 dây động cơ Phải (`M1, M2`) | Cấp áp động cơ phải |
| **TB6612FNG (An toàn & Nguồn)** | `STBY` | **`GPIO 33`** | Ngắt cứng E-Stop từ Safety Shield (`PIN_STBY`) |
| | `VM` | `VBAT+` (11.1V) | Nguồn công suất động cơ |
| | `VCC` | `3V3` | Nguồn logic 3.3V |
| | `GND` (cả 3 chân) | `GND` | Nối đủ mass công suất & logic |
| **Encoder Motor Trái (6-pin)** | `VCC` | `3V3` | Nguồn Hall sensor 3.3V |
| | `GND` | `GND` | Mass chung |
| | `C1 (A)` | **`GPIO 34`** | Kênh A trái – giải mã 4× (`PIN_ENC_L_A`) |
| | `C2 (B)` | **`GPIO 35`** | Kênh B trái – giải mã 4× (`PIN_ENC_L_B`) |
| **Encoder Motor Phải (6-pin)** | `VCC` | `3V3` | Nguồn Hall sensor 3.3V |
| | `GND` | `GND` | Mass chung |
| | `C1 (A)` | **`GPIO 32`** | Kênh A phải – giải mã 4× (`PIN_ENC_R_A`) |
| | `C2 (B)` | **`GPIO 19`** | Kênh B phải – giải mã 4× (`PIN_ENC_R_B`) |
| **Cầu chia áp Pin** | Điểm giữa $33\text{k}\Omega / 10\text{k}\Omega$ | **`GPIO 36` (`VP`)** | Đọc áp pin 3S cắt an toàn $< 9.9\text{ V}$ (`PIN_VBAT_ADC`) |
| **Nút nhấn chuyển Mode** | 1 chân nút nhấn | **`GPIO 4`** | Chân còn lại nối `GND` (dùng `INPUT_PULLUP`) |
| **Còi báo E-Stop (Buzzer)** | Chân `+` | **`GPIO 23`** | Chân `-` nối `GND` (tránh GPIO 15) |
| **LED báo trạng thái** | Có sẵn trên board | **`GPIO 2`** | Sáng khi Safety Shield can thiệp Mức 2/3 |

---

## 3. Quy trình Test An toàn 5 Bước Khi Lắp Xong (Bắt buộc làm theo thứ tự!)

1. **Test nguồn không cắm ESP32:** Bật công tắc, đo đầu ra Mini360 đạt đúng **$5.0\text{ V} \pm 0.1\text{ V}$** và đo điểm giữa cầu chia áp đạt $\approx V_{\text{bat}} / 4.30$ ($\approx 2.6–2.9\text{ V} < 3.3\text{ V}$).
2. **Test IMU & góc nghiêng (nhấc bổng bánh xe khỏi sàn):** Nạp `esp32_twsbr.ino`, mở Serial Monitor `115200`. Nghiêng robot về **phía trước** $\to$ cột `theta_deg` phải **DƯƠNG (`+`)**! Nếu bị âm (`-`), xoay ngược board MPU6050 $180^\circ$ (hoặc đổi dấu `ax, gy` trong `mpu6050_read()`).
3. **Test chiều quay 2 bánh & Encoder:**
   - Khi nghiêng robot về phía trước (`theta_deg > 0`), cả 2 bánh phải quay **tiến về phía trước** để đỡ thân. Bánh nào quay ngược thì đảo 2 dây `M1/M2` của bánh đó ở TB6612FNG!
   - Quay tay từng bánh tiến lên đúng 1 vòng $\to$ giá trị `x` phải tăng khoảng $+0.204\text{ m}$ ($2\pi \times 0.0325$). Nếu `x` giảm âm thì đảo 2 dây `C1/C2` của encoder bánh đó; nếu `x` ra $\approx 0.326\text{ m}$ thì hộp số bạn mua là bản `1:21.3` $\to$ đổi `#define ENCODER_CPR 937.0f`.
4. **Hiệu chỉnh góc thăng bằng tĩnh (`PITCH_MOUNT_OFFSET`):** Giữ robot đứng đúng điểm cân bằng tự nhiên nhất, đọc góc `theta_deg` trên Serial (ví dụ $+1.5^\circ = +0.026\text{ rad}$) rồi điền vào `#define PITCH_MOUNT_OFFSET`.
5. **Chạy thử chế độ `0 (PID)` $\to$ `1 (LQR)` $\to$ `2 (RL PPO + Safety Shield)`:** Dùng tay giữ hờ phía trên khung trong lần đầu thả sàn; thử nghiêng quá $45^\circ$ để kiểm tra còi kêu và motor ngắt cứng tức thời (`STBY = LOW`).
