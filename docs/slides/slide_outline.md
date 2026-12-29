# Đề cương Slide Bảo vệ (10 – 12 phút trình bày + 5 phút Hỏi đáp)
## Đồ án ME6615 – Đề tài số 5: Robot Cân bằng Hai bánh Tự học

> **Nguyên tắc thiết kế:** Đúng **14 slide** (~45–50 giây/slide), ít chữ, ưu tiên sơ đồ, phương trình lõi và biểu đồ định lượng từ `results/figures/`.

1. **Slide 1 – Trang bìa:** Tên đề tài, Học phần ME6615, Danh sách 3 thành viên & vai trò, Ảnh robot URDF/thực tế.
2. **Slide 2 – Bối cảnh, Câu hỏi Kỹ thuật & Giả thuyết (R1):** Tại sao cần RL + Safety Shield cho TWSBR? 3 giả thuyết định lượng H1–H3.
3. **Slide 3 – Yêu cầu Định lượng & Kiến trúc 3 Luồng (R1):** Bảng 7 chỉ tiêu Q1–Q7 và sơ đồ 3 luồng (*Năng lượng – Vật chất – Thông tin*).
4. **Slide 4 – Thiết kế Cơ khí Mini & URDF (R2):** Kết cấu 3 tầng Formex/Mica ($13\times 7\times 16\text{ cm}$, $0.60\text{ kg}$), tính mô-men GA25-370 & kiểm tra bền trục 4 mm ($n = 2.26$), ảnh mô hình URDF/Webots.
5. **Slide 5 – Thiết kế Hệ điện, ESP32 & BOM Sinh viên (R3):** Sơ đồ khối nguồn & cầu chia áp ADC đo pin, BOM tối ưu chi phí (~605k VNĐ / 3 người), ngân sách công suất ($6.41\text{ W} \to \sim 166\text{ phút}$ chạy pin 3× 18650).
6. **Slide 6 – Mô hình Bond Graph Điện–Cơ (R4 – Trọng tâm):** Hiển thị `modeling/bond_graph/twsbr_bond_graph.svg`, giải thích chuỗi $MSe \to GY \to TF(1/34) \to 0\text{-junction} \to MTF$ và thủ tục gán nhân quả tích phân (SCAP).
7. **Slide 7 – Phương trình Trạng thái & Kiểm chứng Mô hình (R4):** Ma trận khối lượng $M(\theta)$ (quán tính rô-to quy đổi $J_{\text{eq}}$), 4 cực vòng hở ($+7.09\text{ rad/s}$), hạng điều khiển/quan sát = 4/4, chèn `fig01_bond_graph_validation.png`.
8. **Slide 8 – Cảm biến & Bộ lọc Kalman 2 Trạng thái (R5):** Hiệu chuẩn MPU6050 + Encoder 1496 CPR; chèn `fig02_sensor_kalman_filter.png` (Kalman đạt $0.075^\circ$ so với Complementary $0.618^\circ$).
9. **Slide 9 – Hệ thống Điều khiển Phân cấp: PID, LQR, MPC (R6):** Kiến trúc 3 tầng, Cascade PID có back-calculation anti-windup, DLQR và Linear MPC có ràng buộc cứng điện áp.
10. **Slide 10 – Thành phần AI: Học tăng cường SAC/PPO & Domain Randomization (R7):** Định nghĩa $(s \in \mathbb{R}^7, a \in [-1,1], r_t)$, cơ chế tách Train/Val/Test không rò rỉ dữ liệu, chèn `fig03_rl_learning_curves.png` (mean ± std qua 3 seeds).
11. **Slide 11 – Lớp Bảo vệ An toàn Độc lập 3 Mức (R7):** Sơ đồ hoạt động Mức 1 (Slew/Sat), Mức 2 (Lyapunov LQR Fallback tại $|\theta| \ge 18^\circ$), Mức 3 (Hardware `STBY` E-Stop tại $|\theta| > 45^\circ$ hoặc pin $< 9.9\text{ V}$).
12. **Slide 12 – Kết quả Mô phỏng Tích hợp SIL (R8):** Chèn `fig04_benchmark_responses.png`, `fig05_tracking_and_metrics.png` và bảng định lượng tổng hợp qua T1–T5 (đối chứng cả ablation `PPO_Raw` vs `PPO_Shield` và `SAC`).
13. **Slide 13 – Triển khai Phần cứng ESP32 & Phân tích Sim-to-Real (R8):** Quy trình export `rl_policy.h` (18 KB, suy luận $< 0.5\text{ ms}$ @ 200 Hz), clip demo ngắn robot thật, phân tích giới hạn & rủi ro (backlash, ma sát tĩnh, độ trễ).
14. **Slide 14 – Kết luận, Đối chiếu R1–R8 & Hướng phát triển:** Tổng kết 7/7 chỉ tiêu đạt, link kho mã nguồn GitHub tái lập được, cảm ơn & Q&A.

---

## Bộ Câu hỏi Phản biện Dự kiến (Q&A 5 phút)
1. **Hỏi về R4 (Bond Graph):** *Tại sao có nút 0-junction sau hộp số TF?* → Đáp: Vì stato động cơ gắn cứng trên thân con lắc ngược; theo định luật III Newton, mô-men truyền lên bánh ($+\tau_w$) sinh ra mô-men phản lực ngược chiều ($-\tau_w$) tác dụng vào thân, đồng thời vận tốc tương đối trục bánh so với thân là $\omega_w - \dot{\theta}$ (đúng định nghĩa bảo toàn flow tại nút 0!).
2. **Hỏi về R4 (Quán tính):** *Quán tính rô-to $J_m$ rất nhỏ ($1.2\times 10^{-6}$), bỏ qua được không?* → Đáp: Không! Khi quy đổi qua hộp số $N = 34$, nó khuếch đại $N^2 = 1156$ lần ($J_{\text{eq}} = 0.00277\text{ kg}\cdot\text{m}^2$, tương đương $\sim 2.6\text{ kg}$ khối lượng tịnh tiến quy đổi — gấp hơn 4 lần khối lượng thật của xe mini!), bỏ qua sẽ gây sai lệch cực vòng hở nghiêm trọng.
3. **Hỏi về R7 (RL & Rò rỉ dữ liệu):** *Làm sao đảm bảo RL không học thuộc kịch bản test?* → Đáp: Tập Train chỉ dùng dải tải $\le +35\%$ và đẩy $\le 0.9\text{ N}$ trên seed 101–103; chọn checkpoint hoàn toàn bằng 12 kịch bản Validation cố định (seed 2026); bộ Test T1–T5 (seed 9999) chứa tải OOD $+50\%$ ($+250\text{ g}$) và lực đẩy $1.2\text{ N}$ chưa từng xuất hiện lúc huấn luyện.
4. **Hỏi về R7 (Safety Shield):** *Nếu mạng RL đưa ra lệnh sai ở góc lớn thì sao?* → Đáp: Safety Shield chạy hoàn toàn độc lập ở tầng dưới, kiểm tra điều kiện năng lượng Lyapunov $V(\mathbf{x}_{k+1})$ một bước tới; nếu lệnh RL làm tăng năng lượng mất ổn định khi $|\theta| \ge 18^\circ$, Shield tự chuyển sang LQR dự phòng và khi $|\theta| > 45^\circ$ kéo chân cứng `STBY` của TB6612FNG xuống LOW để cắt động cơ tức thời.
5. **Hỏi về Sim-to-Real:** *Mạng nơ-ron RL có chạy kịp trên ESP32 không?* → Đáp: Mạng Actor có cấu trúc gọn $7 \to 64 \to 64 \to 1$ (~4.7k tham số `float32`, ~18.7 KB Flash), chỉ khoảng 9.2k phép nhân–cộng MAC, chạy trên FPU 240 MHz của ESP32 mất $< 0.5\text{ ms}$, nhỏ hơn 10 lần chu kỳ lấy mẫu $5\text{ ms}$ (200 Hz).
