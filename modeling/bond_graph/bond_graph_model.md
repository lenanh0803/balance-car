# Mô hình hóa Bond Graph & Động lực học Hệ thống (R4)

## 1. Sơ đồ Bond Graph Chuỗi Truyền động Điện–Cơ
Sơ đồ Bond Graph đầy đủ của robot cân bằng hai bánh được xây dựng theo ký pháp chuẩn **Paynter–Karnopp** (xem hình vector độ phân giải cao tại `modeling/bond_graph/twsbr_bond_graph.svg`), mô tả xuyên suốt 3 miền năng lượng liên thông:

1. **Miền Điện (2 động cơ DC đấu song song điều khiển cùng điện áp $u(t)$):**
   - Nguồn nỗ lực điều biến $MSe: u(t)$ cấp điện áp từ driver cầu H TB6612FNG.
   - Nút $1$-junction (dòng phần ứng chung $i_a$) liên kết phần tử quán tính điện $I: L_a$ (tích lũy từ thông $p_a = L_a i_a$) và phần tử tiêu tán $R: R_a$ (tổn hao Joule $v_R = R_a i_a$).
   - Phần tử chuyển đổi điện–cơ **Gyrator ($GY: K_t$)** chuyển dòng điện $i_a$ thành mô-men điện từ $\tau_m = 2 K_t i_a$ và vận tốc góc $\omega_m$ thành sức phản điện động $e_b = K_e \omega_m$.
2. **Miền Truyền động Hộp số & Khớp Phản lực:**
   - Nút $1$-junction trục động cơ ($\omega_m$) gồm quán tính rô-to $I: 2J_m$ và ma sát nhớt $R: 2b_m$.
   - Phần tử **Transformer ($TF: 1/N$)** mô hình hóa hộp số kim loại GA25-370 tỷ số truyền $N = 34$, hiệu suất $\eta_g = 0.78$:
     $$\omega_m = N \omega_{\text{rel}}, \qquad \tau_w = \eta_g N \tau_{m,\text{out}}$$
   - Nút **$0$-junction (mô-men chung $\tau_w$)** phản ánh định luật III Newton giữa bánh xe và thân robot (vì stato động cơ gắn cứng trên thân!):
     $$\omega_{\text{rel}} = \omega_w - \dot{\theta} = \frac{\dot{x}}{r} - \dot{\theta}, \qquad \tau_{\text{wheel}} = +\tau_w, \qquad \tau_{\text{body}} = -\tau_w$$
3. **Miền Cơ (Bánh xe + Con lắc ngược):**
   - Nút $1$-junction quay bánh ($\omega_w$) chứa quán tính bánh $I_w$ và ma sát lăn $2 b_{w1}$, nối qua $TF(r)$ ($v_x = r \omega_w$) tới nút $1$-junction tịnh tiến ($\dot{x}$) mang khối lượng tổng $M_w + M_p$ và nguồn lực đẩy nhiễu $Se: F_{\text{ext}}(t)$.
   - Nút $1$-junction quay thân ($\dot{\theta}$) chứa quán tính $I_p$, cản quay $b_p$, mô-men trọng trường $Se: M_p g l \sin\theta$, và ghép nối động học phi tuyến với nút $\dot{x}$ qua **Modulated Transformer ($MTF(\theta)$)** theo quan hệ vận tốc trọng tâm thân:
     $$\dot{x}_p = \dot{x} + l\dot{\theta}\cos\theta, \qquad \dot{z}_p = -l\dot{\theta}\sin\theta$$

---

## 2. Gán Nhân quả Tích phân (SCAP – Sequential Causality Assignment)

Thực hiện thủ tục SCAP theo đúng thứ tự ưu tiên chuẩn:
1. **Nguồn nỗ lực ($MSe: u$, $Se: M_p g$, $Se: F_{\text{ext}}$):** Bắt buộc xuất nỗ lực ($e \to$ hệ thống).
2. **Gán nhân quả tích phân cho các phần tử tích trữ ($I$):**
   - $I: L_a$ nhận điện áp $v_L$ và xuất dòng $i_a = p_a / L_a$ (**nhân quả tích phân** $\to$ xác định dòng chung của nút $1(i_a)$).
   - $I: M_w + M_p$ xác định vận tốc $\dot{x}$ (trạng thái động lượng tịnh tiến $p_x$).
   - $I: I_p$ xác định vận tốc góc $\dot{\theta}$ (trạng thái mô-men động lượng $p_\theta$).
   - Các phần tử quán tính cứng liên kết ràng buộc động học ($I: 2J_m$, $I: I_w$) mang **nhân quả đạo hàm (derivative causality)** và được gom vào ma trận khối lượng tổng quát $M(\theta)$ mà không phát sinh vòng đại số (*algebraic loop*).
3. **Truyền qua $GY$, $TF$, $MTF$ và nút $0, 1$:** Hoàn tất nhân quả cho các phần tử $R$ ($R_a, 2b_m, 2b_{w1}, b_p$). Không có xung đột nhân quả!

---

## 3. Rút Hệ Phương trình Trạng thái

### 3.1. Mô hình Phi tuyến Đầy đủ 5 Trạng thái (từ Bond Graph có $L_a$)
Vector trạng thái năng lượng: $\mathbf{x}_{\text{BG}} = [x,\; \dot{x},\; \theta,\; \dot{\theta},\; i_a]^T$:

$$\begin{aligned}
L_a \frac{d i_a}{dt} &= u(t) - R_a i_a - K_e N \left(\frac{\dot{x}}{r} - \dot{\theta}\right) \\
\tau_w &= 2 \eta_g N K_t i_a - 2 N^2 b_m \left(\frac{\dot{x}}{r} - \dot{\theta}\right) \\
M(\theta)\begin{bmatrix}\ddot{x} \\ \ddot{\theta}\end{bmatrix} &= \begin{bmatrix} M_p l \sin\theta\,\dot{\theta}^2 + \dfrac{\tau_w}{r} - \dfrac{2 b_{w1}}{r^2}\dot{x} + F_{\text{ext}}(t) \\[6pt] M_p g l \sin\theta - \tau_w - b_p \dot{\theta} + F_{\text{ext}}(t)\,l\cos\theta \end{bmatrix}
\end{aligned}$$

trong đó ma trận khối lượng đối xứng xác định dương $M(\theta)$ (tính cả quán tính rô-to quy đổi $J_{\text{eq}} = 2 N^2 J_m = 0.00277\text{ kg}\cdot\text{m}^2$):
$$M(\theta) = \begin{bmatrix} M_p + M_w + \dfrac{I_w + J_{\text{eq}}}{r^2} & M_p l \cos\theta - \dfrac{J_{\text{eq}}}{r} \\[8pt] M_p l \cos\theta - \dfrac{J_{\text{eq}}}{r} & I_p + M_p l^2 + J_{\text{eq}} \end{bmatrix}$$

### 3.2. Mô hình Rút gọn 4 Trạng thái (Euler–Lagrange khi bỏ qua hằng số thời gian điện nhanh $\tau_e = L_a/R_a = 0.31\text{ ms}$)
Đặt $L_a \to 0 \implies i_a = \frac{u - K_e N(\dot{x}/r - \dot{\theta})}{R_a}$, thu được:
$$\tau_w = \alpha u - \beta \left(\frac{\dot{x}}{r} - \dot{\theta}\right), \qquad \alpha = \frac{2 \eta_g N K_t}{R_a} = 0.0963\text{ N}\cdot\text{m/V}, \qquad \beta = \frac{2 \eta_g N^2 K_t K_e}{R_a} + 2 N^2 b_m = 0.0405\text{ N}\cdot\text{m}\cdot\text{s/rad}$$

### 3.3. Tuyến tính hóa quanh điểm cân bằng thẳng đứng ($\theta = 0, \dot{\theta} = 0$)
Với $\sin\theta \approx \theta$, $\cos\theta \approx 1$, $\dot{\theta}^2 \approx 0$, hệ 4 trạng thái $\mathbf{x} = [x, \dot{x}, \theta, \dot{\theta}]^T$ viết dưới dạng:
$$\dot{\mathbf{x}} = A\mathbf{x} + B u + B_d F_{\text{ext}}$$
Các ma trận $A, B$ chính xác, nghiệm cực vòng hở (gồm 1 cực dương bất ổn đặc trưng của con lắc ngược), hạng ma trận điều khiển được $\text{rank}(\mathcal{C}) = 4$ và kiểm chứng chéo với Bond Graph 5 trạng thái được tính và xuất tự động bằng `modeling/validation/validate_models.py`.
