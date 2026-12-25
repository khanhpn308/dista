# Đặc tả Kỹ thuật Triển khai Module C — Hợp nhất Cảm biến trên Đa tạp (SWF Backend)

Tài liệu này xác lập đặc tả kỹ thuật đầy đủ cho việc thiết kế, kiểm chứng và đóng gói **Module C (Sliding-Window Factor Graph Backend & Estimation Theory)** trong hệ thống đo khoảng cách bề mặt đa cảm biến trên thiết bị Android. Kế thừa tập ứng viên độ trễ từ Module A (`docs/module_a_implementation_spec.md`) và các gói dữ liệu thị giác – quán tính từ Module B (`docs/module_b_implementation_spec.md`) theo các quy ước đã khóa tại `ADR-001` và `ADR-002`, Module C đóng vai trò bộ não toán học hợp nhất ba luồng đo có bản chất vật lý và tần số lấy mẫu khác biệt vào một bài toán ước lượng cực đại hậu nghiệm (MAP) trên cửa sổ trượt, đồng thời tự hiệu chuẩn trực tuyến độ lệch đồng hồ âm–ảnh $\delta t$, kháng nhiễu đa đường và bảo toàn tính nhất quán hiệp phương sai.

---

## 1. Phạm vi Chức năng và Hợp đồng Dữ liệu Liên Module

Trong kiến trúc xử lý ba luồng thời gian thực trên thiết bị di động, Module C vận hành tại luồng **SWF Backend** với tần số giải khung khóa mục tiêu `10–20 Hz` (kết hợp lan truyền tiến bằng IMU để xuất giao diện mượt ở `20–30 Hz`), tách biệt hoàn toàn khỏi luồng Audio DSP ưu tiên thời gian thực (Module A) và luồng Vision + IMU Preintegration (Module B). Thay vì kết hợp hai kênh cảm biến bằng quy tắc chuyển mạch ngưỡng cứng vốn dễ gây giật cục khi chuyển cảnh, Module C giải tối ưu phi tuyến lặp đồng thời quỹ đạo ngắn hạn, tham số hình học bức tường mục tiêu và độ lệch thời gian giữa hai kênh cảm biến. Bảng dưới đây quy định hợp đồng giao diện dữ liệu vào và ra của Module C.

| Thành phần giao tiếp | Nguồn / Đích | Định dạng & Thông số kỹ thuật | Yêu cầu đồng bộ & Ràng buộc xử lý |
| :--- | :--- | :--- | :--- |
| **Ứng viên Sonar** | Từ Module A (`SonarDspWorker`) | Tối đa $J_{\max} = 8$ ứng viên đã ghép cặp Up–Down $\{(\hat{\tau}_{k,j}, \mathrm{PSR}_{k,j}, \hat{v}_{r,k,j})\}$ (với $\mathrm{PSR}$ theo z-score median/MAD của `compute_psr()`), cờ nhị phân `is_unclipped` ($I_{\text{valid}} = 1 \iff I_{\text{clip}} = 0$). | Đẩy qua hàng đợi khóa vòng không khóa ở nhịp `6,25 Hz` ($T_{\text{PRI}} = 160\text{ ms}$); gắn mốc thời gian **`CLOCK_BOOTTIME`** (ns) quy chiếu về **trung điểm cặp Up–Down chirp** ($t_{\text{sonar}} = t_{\text{up,start}} + 60\text{ ms}$). |
| **Nhân tử VIO & Khung khóa** | Từ Module B (`VioFrontendWorker`) | Các cặp điểm theo dõi IC-KLT đã khử méo (`LENS_DISTORTION`) và quy đổi về tọa độ chuẩn hóa $\bar{\mathbf{u}}_i^l = \mathbf{K}_{\text{stream}}^{-1}[u, v, 1]^\top$ (scale `LENS_INTRINSIC_CALIBRATION` từ sensor gốc về `640×480` theo `ADR-002 §4`), tích phân trước IMU $(\Delta\tilde{\mathbf{R}}_{ij}, \Delta\tilde{\mathbf{v}}_{ij}, \Delta\tilde{\mathbf{p}}_{ij})$, hiệp phương sai $\boldsymbol{\Sigma}_{\text{imu},ij}$, Jacobian bias, cùng tín hiệu dẫn đường `expansion_rate_s_inv` ($\alpha_z = -\dot{Z}/Z$), `z_dot_over_z_s_inv`, $\rho_{\text{inlier}}$ và cờ `plane_switch_detected`. | Gắn mốc `CLOCK_BOOTTIME` đơn điệu tăng; gắn nhãn khung khóa (keyframe) theo thị sai hoặc chu kỳ thời gian; kèm chỉ số kết cấu $\lambda_{\min}(\mathbf{M}_l)$ (thang `float32` $[0,255]$, $|\Omega_l|=225$) và tiêu cự quy đổi $(f_x', f_y')$. |
| **Ngoại tham số & Môi trường** | Cấu hình thiết bị & Cảm biến | Ngoại tham số $(\mathbf{R}_{BC}, \mathbf{p}_{BC})$, tọa độ loa–micro $(\mathbf{p}_{Bs}, \mathbf{p}_{Bm})$ (với $d_{sm} = 0{,}14\text{ m}$ trên `realme RMX3461`), nhiệt độ $T\;[^\circ\text{C}]$. | Đọc `TYPE_AMBIENT_TEMPERATURE` nếu hỗ trợ, mặc định $T_0 = 25^\circ\text{C}$ ($c_0 = 346{,}45\text{ m/s}$) kèm bất định $\sigma_T$. |
| **Khoảng cách & Pháp tuyến** | Xuất ra giao diện người dùng | Khoảng cách vuông góc $d_{\perp,k}$ từ tâm quang học camera tới tường, độ bất định bất biến gauge $\sigma_{d,k}$, pháp tuyến $\mathbf{n}$ và $\delta t$. | Giải SWF ở `10–20 Hz` (tổng tải `3,0–8,0 ms/khung khóa` trên lõi ARM Cortex-A7x); lan truyền tiến IMU giữa các khung khóa để cập nhật UI `20–30 Hz`. |

---

## 2. Hệ Quy chiếu, Không gian Trạng thái và Phép toán Đa tạp

Để tránh lỗi khóa khớp (gimbal lock) và sai số tuyến tính hóa khi dùng góc Euler, toàn bộ biến xoay và pháp tuyến mặt phẳng được biểu diễn trực tiếp trên nhóm Lie $\mathrm{SO}(3)$, $\mathrm{SE}(3)$ và mặt cầu đơn vị $\mathbb{S}^2$ theo quy ước đại số Lie trong tài liệu của Solà và Barfoot. Ba hệ tọa độ trực chuẩn thuận tay phải được định nghĩa thống nhất gồm hệ thế giới $\{W\}$ có trục $z$ hướng ngược vector trọng trường $\mathbf{g}^W = [0, 0, -g]^\top$, hệ thân/IMU $\{B\}$ và hệ camera $\{C\}$ liên kết cứng với $\{B\}$ qua cặp ngoại tham số $(\mathbf{R}_{BC}, \mathbf{p}_{BC})$ biến đổi từ $\{C\}$ sang $\{B\}$. Vị trí tâm loa và micro trong hệ $\{B\}$ là hai vector cố định $\mathbf{p}_{Bs}, \mathbf{p}_{Bm} \in \mathbb{R}^3$ với khoảng cách rò trực tiếp $d_{sm} = \|\mathbf{p}_{Bs} - \mathbf{p}_{Bm}\|_2$ và trung điểm âm học $\mathbf{p}_{Ba} = \frac{1}{2}(\mathbf{p}_{Bs} + \mathbf{p}_{Bm})$.

Trạng thái động học tại khung khóa $k$ bao gồm tư thế $\mathbf{T}_k = (\mathbf{R}_k, \mathbf{p}_k) \in \mathrm{SE}(3)$ biến đổi từ $\{B_k\}$ sang $\{W\}$, vận tốc tuyến tính $\mathbf{v}_k \in \mathbb{R}^3$ và cặp thiên lệch IMU $(\mathbf{b}_{g,k}, \mathbf{b}_{a,k}) \in \mathbb{R}^6$. Thống nhất theo **`ADR-002 §1`** trên toàn hệ thống (Module A, B, C, D), mặt phẳng tường mục tiêu được tham số hóa tối giản theo dạng Hesse $\pi = (\mathbf{n}, d)$ với vector pháp tuyến đơn vị $\mathbf{n} \in \mathbb{S}^2$ **hướng từ không gian phòng đi vào mặt tường** (cùng nửa không gian nhìn tới của camera, thỏa $\mathbf{n}_{C_0}^\top \mathbf{e}_3 > 0$) và độ dời có dấu $d \in \mathbb{R}$ thỏa mãn phương trình $\mathbf{n}^\top \mathbf{x} = d$ với mọi điểm $\mathbf{x} \in \pi$ ($d > 0$ khi gốc $\{W\}$ nằm ở phía phòng trước tường). Điều kiện vật lý camera đứng phía trước mặt phẳng tường là $d_{\perp,k} = d_{C_k} = d - \mathbf{n}^\top \mathbf{p}_{C_k} > 0$, giúp bảo toàn đồng nhất dấu dương trong mô hình nguồn ảnh §3.1, ma trận Homography §3.2, độ sâu tia $Z_i > 0$, vận tốc hướng tâm tiến vào tường $v_r = -\dot{d}_\perp = +\mathbf{n}^\top \mathbf{v}_k$ (khớp $\alpha_z$ của Module B và Doppler của Module A) và toàn bộ Jacobian §6.1–6.2.

Vector trạng thái tối ưu hóa trên cửa sổ trượt gồm $W$ khung khóa cùng độ lệch đồng hồ âm–ảnh $\delta t$ được định nghĩa như sau:

$$\mathcal{X} = \left\{ \mathbf{x}_0, \mathbf{x}_1, \dots, \mathbf{x}_{W-1}, \pi, \delta t \right\}, \qquad \mathbf{x}_k = \left\{ \mathbf{R}_k, \mathbf{p}_k, \mathbf{v}_k, \mathbf{b}_{g,k}, \mathbf{b}_{a,k} \right\}$$

Khoảng cách vuông góc có dấu dương $d_{\perp,k}$ từ tâm quang học camera $\mathbf{p}_{C_k} = \mathbf{p}_k + \mathbf{R}_k \mathbf{p}_{BC}$ tại khung khóa $k$ tới bức tường mục tiêu và độ bất định bất biến gauge $\sigma_{d,k}$ xuất ra giao diện được tính trực tiếp từ trạng thái và hiệp phương sai biên $\mathbf{P}_{\text{sub},k} \in \mathbb{R}^{9\times 9}$ của khối $(\delta\boldsymbol{\phi}_k, \delta\mathbf{p}_k, \delta\boldsymbol{\xi}_\pi, \delta d)$ (trích từ $\mathbf{\Lambda}^{-1}$, tuyệt đối không dùng riêng $\sqrt{\mathbf{P}_{dd}}$ vì $d$ phụ thuộc gauge tịnh tiến):

$$d_{\perp,k} = d - \mathbf{n}^\top \left(\mathbf{p}_k + \mathbf{R}_k \mathbf{p}_{BC}\right) > 0$$

$$\sigma_{d,k}^2 = \mathbf{J}_{d_{\perp,k}}\,\mathbf{P}_{\text{sub},k}\,\mathbf{J}_{d_{\perp,k}}^\top, \qquad \mathbf{J}_{d_{\perp,k}} = \begin{bmatrix} \mathbf{n}^\top \mathbf{R}_k[\mathbf{p}_{BC}]_\times & -\mathbf{n}^\top & -\mathbf{p}_{C_k}^\top \mathbf{B}_{\mathbf{n}} & 1 \end{bmatrix}$$

Phép cập nhật gia số trên đa tạp $\hat{\mathcal{X}} \leftarrow \hat{\mathcal{X}} \oplus \delta\mathcal{X}$ sử dụng nhất quán nhiễu loạn phải trên $\mathrm{SO}(3)$ và ánh xạ mũ trên không gian tiếp tuyến của mặt cầu đơn vị $\mathbb{S}^2$:

$$\mathbf{R}_k \leftarrow \mathbf{R}_k \operatorname{Exp}(\delta\boldsymbol{\phi}_k), \qquad \mathbf{n} \leftarrow \operatorname{Exp}_{\mathbb{S}^2}(\mathbf{n}, \mathbf{B}_{\mathbf{n}} \delta\boldsymbol{\xi}_\pi), \qquad \mathbf{u} \leftarrow \mathbf{u} + \delta\mathbf{u}$$

trong đó $\delta\boldsymbol{\phi}_k \in \mathbb{R}^3$, $\delta\boldsymbol{\xi}_\pi \in \mathbb{R}^2$, $\mathbf{u}$ đại diện cho các biến Euclid $(\mathbf{p}_k, \mathbf{v}_k, \mathbf{b}_{g,k}, \mathbf{b}_{a,k}, d, \delta t)$, còn ánh xạ mũ và logarit trên $\mathbb{S}^2$ được chốt công thức đóng (để khớp Golden Vector giữa Python và C++17):

$$\operatorname{Exp}_{\mathbb{S}^2}(\mathbf{n}, \mathbf{v}) = \cos(\|\mathbf{v}\|_2)\,\mathbf{n} + \operatorname{sinc}(\|\mathbf{v}\|_2)\,\mathbf{v}, \qquad \mathbf{v} = \mathbf{B}_{\mathbf{n}}\delta\boldsymbol{\xi}_\pi \perp \mathbf{n}$$

$$\operatorname{Log}_{\mathbb{S}^2}(\bar{\mathbf{n}}, \hat{\mathbf{n}}) = \frac{\theta}{\sin\theta}\left(\hat{\mathbf{n}} - (\bar{\mathbf{n}}^\top \hat{\mathbf{n}})\bar{\mathbf{n}}\right), \qquad \theta = \arccos\!\left(\operatorname{clamp}(\bar{\mathbf{n}}^\top \hat{\mathbf{n}}, -1, 1)\right)$$

Toán tử hiệu ngược $\ominus$ dùng quanh điểm chốt biên hóa $\bar{\mathcal{X}}$ được định nghĩa đối xứng: $\delta\boldsymbol{\phi}_k = \operatorname{Log}(\bar{\mathbf{R}}_k^\top \hat{\mathbf{R}}_k)$, $\delta\boldsymbol{\xi}_\pi = \mathbf{B}_{\bar{\mathbf{n}}}^\top \operatorname{Log}_{\mathbb{S}^2}(\bar{\mathbf{n}}, \hat{\mathbf{n}})$ và $\delta\mathbf{u} = \hat{\mathbf{u}} - \bar{\mathbf{u}}$. Để hệ cơ sở tiếp tuyến $\mathbf{B}_{\mathbf{n}} \in \mathbb{R}^{3\times 2}$ không bị nhảy gián đoạn giữa các vòng lặp LM và giữa điểm chốt biên hóa $\bar{\mathbf{n}}$ với trạng thái hiện tại $\hat{\mathbf{n}}$, $\mathbf{B}_{\mathbf{n}_0}$ được khởi tạo trực chuẩn một lần khi thiết lập mặt phẳng, sau đó mọi lần cập nhật $\mathbf{n} \leftarrow \operatorname{Exp}_{\mathbb{S}^2}(\mathbf{n}, \mathbf{B}_{\mathbf{n}}\delta\boldsymbol{\xi}_\pi)$ đồng thời **vận chuyển song song (parallel transport)** hai cột của $\mathbf{B}_{\mathbf{n}}$ bằng phép xoay ngắn nhất từ $\mathbf{n}_{\text{cũ}}$ sang $\mathbf{n}_{\text{mới}}$: $\mathbf{B}_{\mathbf{n}_{\text{mới}}} = \mathbf{R}_{\text{pt}}(\mathbf{n}_{\text{cũ}} \to \mathbf{n}_{\text{mới}})\,\mathbf{B}_{\mathbf{n}_{\text{cũ}}}$.

---

## 3. Mô hình Phần dư Ba Kênh và Hiệp phương sai Thích nghi

Hàm mục tiêu của bộ giải SWF kết hợp phần dư từ ba kênh cảm biến độc lập về mặt nhiễu đo, trong đó mỗi phần dư được chuẩn hóa bởi ma trận hiệp phương sai phản ánh chất lượng tín hiệu tức thời.

### 3.1. Phần dư âm thanh theo mô hình nguồn ảnh và bù sai số vật lý

Do nhịp Sonar (`6,25 Hz`, $T_{\text{PRI}} = 160\text{ ms}$) chạy bất đồng bộ với khung khóa Camera (`10–20 Hz`), mỗi gói đo âm thanh có mốc thời gian phần cứng $t_{\text{sonar}}$ (trung điểm cặp Up–Down chirp trên `CLOCK_BOOTTIME`) được gắn với khung khóa gần nhất $k$ (mốc $t_k$) thông qua độ lệch thời gian hiệu dụng:

$$\Delta t_{\text{eff}} = (t_{\text{sonar}} - t_k) + \delta t = \Delta t_{ak} + \delta t$$

trong đó $\Delta t_{ak} = t_{\text{sonar}} - t_k$ là hằng số đã biết từ phần cứng. Tại thời điểm phát–thu hiệu dụng $t_a = t_k + \Delta t_{\text{eff}}$, tư thế thiết bị được nội suy tuyến tính bậc 1 từ trạng thái khung khóa $k$ bằng $\mathbf{p}(t_a) \approx \mathbf{p}_k + \mathbf{v}_k \Delta t_{\text{eff}}$ và $\mathbf{R}(t_a) \approx \mathbf{R}_k \mathbf{R}_{\delta t}$ với $\mathbf{R}_{\delta t} = \operatorname{Exp}(\hat{\boldsymbol{\omega}}_k \Delta t_{\text{eff}})$ và $\hat{\boldsymbol{\omega}}_k = \tilde{\boldsymbol{\omega}}_k - \mathbf{b}_{g,k}$. Tọa độ loa và micro trong hệ $\{W\}$ lần lượt là $\mathbf{s}(t_a) = \mathbf{p}(t_a) + \mathbf{R}(t_a)\mathbf{p}_{Bs}$ và $\mathbf{m}(t_a) = \mathbf{p}(t_a) + \mathbf{R}(t_a)\mathbf{p}_{Bm}$. Theo mô hình nguồn ảnh (Image Source Model), nguồn ảnh ảo bậc 1 của loa qua mặt phẳng tường $\pi$ là:

$$\tilde{\mathbf{s}}(t_a; \pi) = \mathbf{s}(t_a) + 2\left(d - \mathbf{n}^\top \mathbf{s}(t_a)\right)\mathbf{n}$$

Thời gian truyền lý thuyết từ nguồn ảnh tới micro là $\tau(\mathcal{X}) = \|\tilde{\mathbf{s}}(t_a; \pi) - \mathbf{m}(t_a)\|_2 / c$, tạo nên phần dư âm thanh vô hướng:

$$r_{\text{acou}, k}(\mathcal{X}) = \hat{\tau}_{\text{echo}, k} - \frac{\left\|\tilde{\mathbf{s}}(t_a; \pi) - \mathbf{m}(t_a)\right\|_2}{c}$$

Để đạt độ chính xác mức centimet trong các điều kiện môi trường khác nhau, Module C áp dụng hai cơ chế bù sai số vật lý cho phần dư này:

*   **Bù tốc độ âm thanh theo nhiệt độ $c(T)$:** Vận tốc âm thanh thay đổi theo nhiệt độ môi trường $T\;[^\circ\text{C}]$ theo công thức $c(T) = 331{,}3 + 0{,}606\,T\;\text{m/s}$, tương đương độ nhạy $\Delta d / d = \Delta c / c \approx 0{,}176\%/^\circ\text{C}$. Khi thiết bị không có cảm biến `TYPE_AMBIENT_TEMPERATURE`, hệ thống dùng nhiệt độ tham chiếu $T_0 = 25^\circ\text{C}$ ($c_0 = 346{,}45\text{ m/s}$) và cộng trực tiếp thành phần bất định $\sigma_{\tau, T}^2 = \left(\frac{2r \cdot 0{,}606\,\sigma_T}{c^2}\right)^2 = \left(\hat{\tau}_{\text{echo},k}\,\frac{0{,}606\,\sigma_T}{c}\right)^2$ (với $r \approx \frac{1}{2} c \hat{\tau}_{\text{echo},k}$) vào phương sai đo âm thanh. *(Lưu ý: sai số nhiệt độ thực tế tương quan dọc cửa sổ trượt; khi kiểm chứng NEES ở Chặng 1, cần phân biệt trường hợp $T$ đã biết vs sai số $T$ cố định.)*
*   **Xấp xỉ đồng vị trí loa–micro ở chế độ đa máy:** Khi triển khai trên các dòng máy chưa đo tọa độ $(\mathbf{p}_{Bs}, \mathbf{p}_{Bm})$ riêng biệt, ở cự ly $r \ge 0{,}6\text{ m}$, xấp xỉ đồng vị trí tại trung điểm $\mathbf{p}_{Ba} = \frac{1}{2}(\mathbf{p}_{Bs} + \mathbf{p}_{Bm})$ có sai số quãng đường bị chặn trên bởi $|\Delta r_{\text{colloc}}| \le \frac{d_{sm}^2}{8r}$ (dưới $5{,}6\text{ mm}$ tại $r = 0{,}5\text{ m}$ và dưới $2{,}8\text{ mm}$ tại $r = 1{,}0\text{ m}$ với $d_{sm} \le 0{,}15\text{ m}$). Ở cự ly siêu gần $0{,}3\text{–}0{,}6\text{ m}$, hệ thống sử dụng trực tiếp cặp tọa độ vật lý $(\mathbf{p}_{Bs}, \mathbf{p}_{Bm})$ đã hiệu chuẩn để giữ sai số hình học dưới $5\text{ mm}$.

Phương sai nhiễu đo thích nghi $\sigma_{\text{acou}, k}^2$ (thống nhất cờ `is_unclipped` / $I_{\text{valid}} = 1 - I_{\text{clip}}$ với `docs/module_a_implementation_spec.md` §1 & §3.1) tự động tăng khi tỷ số đỉnh trên búp phụ $\mathrm{PSR}_k$ (theo z-score median/MAD của `compute_psr()`) suy giảm và vô hiệu hóa hoàn toàn nhân tử khi xảy ra bão hòa ADC (`is_unclipped = 0`, tức $I_{\text{clip}} = 1$) hoặc mất đỉnh hợp lệ:

$$\sigma_{\text{acou}, k}^2 = \begin{cases} \sigma_{\tau, 0}^2 \left(1 + \dfrac{\kappa_{\text{psr}}}{\max(\mathrm{PSR}_k - \mathrm{PSR}_{\min}, \epsilon)^2}\right) + \sigma_{\tau, T}^2, & \text{nếu } \texttt{is\_unclipped} = 1\;(I_{\text{clip}} = 0) \text{ và } \mathrm{PSR}_k > \mathrm{PSR}_{\min} \\ +\infty \text{ (loại nhân tử)}, & \text{ngược lại} \end{cases}$$

### 3.2. Phần dư thị giác không tham số điểm 3D (Structureless Homography)

Thay vì đưa hàng trăm tọa độ điểm 3D vào vector trạng thái làm phình kích thước ma trận Hessian, Module C ràng buộc trực tiếp các cặp điểm đặc trưng ở tọa độ ảnh chuẩn hóa $\bar{\mathbf{u}}_i^l = [x_i^l, y_i^l, 1]^\top$ (được Module B theo dõi từ khung khóa $i$ sang khung khóa $j$ sau khi khử méo và chuẩn hóa bằng $\mathbf{K}^{-1}$ ở độ phân giải `640×480`) lên mặt phẳng tường $\pi$ thông qua ma trận Homography cảm sinh $\mathbf{H}_{ji}(\mathcal{X})$:

$$\mathbf{H}_{ji}(\mathcal{X}) = \mathbf{R}_{C_j C_i} + \frac{\mathbf{t}_{C_j C_i}\mathbf{n}_{C_i}^\top}{d_{C_i}}$$

trong đó $\mathbf{R}_{C_i} = \mathbf{R}_i \mathbf{R}_{BC}$, $\mathbf{p}_{C_i} = \mathbf{p}_i + \mathbf{R}_i \mathbf{p}_{BC}$, chuyển động tương đối giữa hai khung camera là $\mathbf{R}_{C_j C_i} = \mathbf{R}_{C_j}^\top \mathbf{R}_{C_i}$ và $\mathbf{t}_{C_j C_i} = \mathbf{R}_{C_j}^\top(\mathbf{p}_{C_i} - \mathbf{p}_{C_j})$, còn tham số mặt phẳng quy về hệ $\{C_i\}$ là $\mathbf{n}_{C_i} = \mathbf{R}_{C_i}^\top \mathbf{n}$ và $d_{C_i} = d - \mathbf{n}^\top \mathbf{p}_{C_i} > 0$ (theo `ADR-002 §1`). Phần dư chiếu lại 2 chiều $\mathbf{r}_{\text{vis}, ij}^l(\mathcal{X})$ và hiệp phương sai **đã quy đổi về tọa độ chuẩn hóa** theo tiêu cự luồng ảnh $(f_x', f_y')$ (`ADR-002 §2 & §4`) cùng trị riêng nhỏ nhất $\lambda_{\min}(\mathbf{M}_l)$ của Structure Tensor (thang `float32` $[0, 255]$, $|\Omega_l| = 225$) được xác định bởi:

$$\mathbf{r}_{\text{vis}, ij}^l(\mathcal{X}) = \begin{bmatrix} x_j^l \\ y_j^l \end{bmatrix} - \pi_{\text{proj}}\!\left(\mathbf{H}_{ji}(\mathcal{X})\bar{\mathbf{u}}_i^l\right), \qquad \boldsymbol{\Sigma}_{\text{vis}, l} = \left(1 + \frac{\lambda_0}{\lambda_{\min}(\mathbf{M}_l)}\right)\operatorname{diag}\!\left(\frac{\sigma_{\text{px}}^2}{(f_x')^2},\; \frac{\sigma_{\text{px}}^2}{(f_y')^2}\right)$$

với $\pi_{\text{proj}}([a, b, c]^\top) = [a/c, b/c]^\top$. Những điểm trên vùng tường trắng trơn có $\lambda_{\min}(\mathbf{M}_l) < \lambda_{\text{th}}$ đã được Module B loại bỏ trước khi đưa vào đồ thị nhân tử. Trước khi đánh giá phần dư và Jacobian, hệ thống bắt buộc áp dụng **kiểm tra chiều dương (cheirality guard)**: loại bỏ cặp điểm nếu $|\mathbf{n}^\top \mathbf{v}_i| \le \epsilon_n$, độ sâu giao tia $Z_i \le Z_{\min}$, hoặc $(\mathbf{P}_{C_j})_z \le Z_{\min}$ (tránh chia cho 0 hoặc chiếu sau tâm quang học).

Tập cặp khung khóa thị giác $\mathcal{V}$ liên kết mỗi khung khóa $j$ với khung khóa tham chiếu/liền trước $i$ trên cửa sổ trượt (tùy cấu hình: cặp liên tiếp $(k-1, k)$ giữ cấu trúc Hessian dải hẹp, hoặc đa khung từ khung mỏ neo trong cửa sổ $W$ để tăng độ dài đường cơ sở thị sai — xem phân tích bộ giải ở Mục 5.2).

### 3.3. Phần dư quán tính 15 chiều từ tích phân trước trên $\mathrm{SO}(3)$

Từ các đại lượng tích phân trước $(\Delta\tilde{\mathbf{R}}_{ij}, \Delta\tilde{\mathbf{v}}_{ij}, \Delta\tilde{\mathbf{p}}_{ij})$ cùng hiệp phương sai $\boldsymbol{\Sigma}_{\text{imu}, ij} \in \mathbb{R}^{15\times 15}$ và các Jacobian hiệu chỉnh bias nhận từ Module B, vector phần dư quán tính 15 chiều $\mathbf{r}_{\text{imu}, ij} = [\mathbf{r}_{\Delta\mathbf{R}}^\top, \mathbf{r}_{\Delta\mathbf{v}}^\top, \mathbf{r}_{\Delta\mathbf{p}}^\top, \mathbf{r}_{\mathbf{b}_g}^\top, \mathbf{r}_{\mathbf{b}_a}^\top]^\top$ nối liền hai khung khóa liên tiếp $i$ và $j$ như sau:

$$\mathbf{r}_{\Delta\mathbf{R}} = \operatorname{Log}\!\left(\left[\Delta\tilde{\mathbf{R}}_{ij}\operatorname{Exp}\!\left(\mathbf{J}_{\Delta\mathbf{R}}^{\mathbf{b}_g}\delta\mathbf{b}_{g,i}\right)\right]^\top \mathbf{R}_i^\top \mathbf{R}_j\right)$$

$$\mathbf{r}_{\Delta\mathbf{v}} = \mathbf{R}_i^\top\!\left(\mathbf{v}_j - \mathbf{v}_i - \mathbf{g}^W \Delta t_{ij}\right) - \left(\Delta\tilde{\mathbf{v}}_{ij} + \mathbf{J}_{\Delta\mathbf{v}}^{\mathbf{b}_g}\delta\mathbf{b}_{g,i} + \mathbf{J}_{\Delta\mathbf{v}}^{\mathbf{b}_a}\delta\mathbf{b}_{a,i}\right)$$

$$\mathbf{r}_{\Delta\mathbf{p}} = \mathbf{R}_i^\top\!\left(\mathbf{p}_j - \mathbf{p}_i - \mathbf{v}_i \Delta t_{ij} - \frac{1}{2}\mathbf{g}^W \Delta t_{ij}^2\right) - \left(\Delta\tilde{\mathbf{p}}_{ij} + \mathbf{J}_{\Delta\mathbf{p}}^{\mathbf{b}_g}\delta\mathbf{b}_{g,i} + \mathbf{J}_{\Delta\mathbf{p}}^{\mathbf{b}_a}\delta\mathbf{b}_{a,i}\right)$$

$$\mathbf{r}_{\mathbf{b}_g} = \mathbf{b}_{g,j} - \mathbf{b}_{g,i}, \qquad \mathbf{r}_{\mathbf{b}_a} = \mathbf{b}_{a,j} - \mathbf{b}_{a,i}$$

---

## 4. Quy trình Khởi tạo Trạng thái và Tái khởi tạo Cục bộ

Các bộ giải tối ưu phi tuyến lặp chỉ đảm bảo hội tụ về cực tiểu toàn cục khi có điểm mồi ban đầu đủ tốt, khóa chặt 4 bậc tự do gauge toàn cục và có cơ chế thoát khỏi giả định tĩnh khi môi trường thay đổi đột ngột.

### 4.1. Khởi tạo trạng thái ban đầu (Bootstrapping)

Trước khi kích hoạt bộ giải SWF, hệ thống xây dựng điểm khởi tạo $\mathcal{X}^{(0)}$ và nhân tử tiên nghiệm khóa gauge ban đầu qua hai bước tuần tự trong `0,3–0,5 s` đầu tiên:

1.  **Khởi tạo quán tính và Khóa Gauge:** Nếu thiết bị gần tĩnh ($\|\tilde{\boldsymbol{\omega}}\| < \omega_{\text{th}}$), tính trực tiếp thiên lệch con quay $\mathbf{b}_{g,0} = \frac{1}{N}\sum \tilde{\boldsymbol{\omega}}_m$ và vector trọng trường đo $\bar{\mathbf{a}}_0 = \frac{1}{N}\sum \tilde{\mathbf{a}}_m$; xác định $\mathbf{R}_0$ sao cho $\mathbf{R}_0 \bar{\mathbf{a}}_0$ trùng phương $-\mathbf{g}^W$ (khóa roll và pitch, đặt yaw $\psi_0 = 0$), đồng thời gán $\mathbf{p}_0 = \mathbf{0}, \mathbf{v}_0 = \mathbf{0}, \mathbf{b}_{a,0} = \mathbf{0}, \delta t_0 = 0$. Nếu thiết bị đang chuyển động trước tường đủ vân, giải bài toán bình phương tối thiểu hiệu chuẩn $\mathbf{b}_{g,0}$ bằng cách khớp xoay tương đối giữa thị giác và tích phân trước con quay $\Delta\tilde{\mathbf{R}}_{k,k+1}$ trên cửa sổ khởi tạo, sau đó căn chỉnh trọng trường $\mathbf{R}_0$ và vận tốc đầu $\mathbf{v}_0$ theo căn chỉnh thị giác–quán tính tuyến tính. Ngay khi khởi tạo, gắn **nhân tử khóa gauge** (prior chặt trên vị trí $\mathbf{p}_0$ và góc yaw $\psi_0$ quanh $\mathbf{g}^W$) cùng **prior yếu cho độ lệch đồng hồ** $\delta t \sim \mathcal{N}(0, \sigma_{\delta t,0}^2)$ ($\sigma_{\delta t,0} = 50\text{ ms}$) để ngăn ma trận Hessian suy biến trước chu kỳ biên hóa đầu tiên và khi thiết bị đứng yên.
2.  **Khởi tạo mặt phẳng $\pi_0 = (\mathbf{n}_0, d_0)$ theo trạng thái kết cấu ảnh (`ADR-002 §1`):** Với nhánh tường đủ vân ($\lambda_{\min}(\mathbf{M}) \ge \lambda_{\text{th}}$) và có đủ dịch chuyển tịnh tiến ($\|\mathbf{t}\| \ge t_{\min}$), ước lượng ma trận Homography $\mathbf{H}_{ji}$ bằng RANSAC từ các cặp điểm KLT của Module B, phân rã SVD chọn nghiệm vật lý $(\mathbf{n}_{C_0}, \mathbf{t}/d_{C_0})$ thỏa mãn **$\mathbf{n}_{C_0}^\top \mathbf{e}_3 > 0$** và đồng nhất với xoay IMU $\Delta\tilde{\mathbf{R}}_{ij}$; sau đó quy đổi $\mathbf{n}_0 = \mathbf{R}_{C_0}\mathbf{n}_{C_0}$. Với nhánh tường trắng trơn ($\lambda_{\min}(\mathbf{M}) < \lambda_{\text{th}}$) **hoặc khi Homography suy biến do thuần xoay** ($\|\mathbf{t}\| < t_{\min}$), khởi tạo pháp tuyến hướng dọc trục quang học vào tường **$\mathbf{n}_0 = +\mathbf{R}_{C_0}\mathbf{e}_3$** và gán phương sai tiên nghiệm lớn trên không gian tiếp tuyến $\mathbb{S}^2$ ($\sigma_{\xi_0} \approx 25^\circ\text{–}30^\circ$) để SWF hiệu chỉnh dần $\mathbf{n}$ ngay khi xuất hiện chuyển động ngang. Ở cả hai nhánh, tỉ lệ mét tuyệt đối được ấn định từ đỉnh Sonar hợp lệ đầu tiên (`is_unclipped = 1`, $\mathrm{PSR} > \mathrm{PSR}_{\min}$) tại trung điểm âm học $\mathbf{p}_{a,0} = \mathbf{p}_0 + \mathbf{R}_0 \mathbf{p}_{Ba}$ (rơi về $\mathbf{p}_{C_0}$ nếu chưa hiệu chuẩn $\mathbf{p}_{Ba}$):

$$d_0 = \frac{c\hat{\tau}_{\text{echo},0}}{2} + \mathbf{n}_0^\top \mathbf{p}_{a,0}$$

### 4.2. Phát hiện đổi mặt phẳng và Tái khởi tạo cục bộ (Plane-Switch & Partial Reset)

Mô hình SWF giả định toàn bộ $W$ khung khóa đang quan sát chung một mặt phẳng tĩnh $\pi$ duy nhất. Khi người dùng lia điện thoại sang bức tường khác, chĩa vào góc phòng hoặc bị vật cản che chắn, nhân tử tiên nghiệm biên hóa cũ sẽ kéo lệch nghiệm. Module C giám sát ba điều kiện đứt gãy độc lập và kích hoạt tái khởi tạo mặt phẳng khi xảy ra liên tiếp đủ ngưỡng:

*   **Đứt gãy hình học thị giác ($N_{\text{fail,kf}} = 3$ khung khóa liên tiếp):** Ảnh đủ vân ($\lambda_{\min}(\mathbf{M}) \ge \lambda_{\text{th}}$) nhưng tỷ lệ điểm inlier khớp với $\mathbf{H}_{ji}(\hat{\mathcal{X}})$ tụt xuống dưới $\rho_{\text{inlier}} < 0{,}4$.
*   **Nhảy bậc âm thanh nhất quán ($N_{\text{fail,sonar}} = 3$ xung Sonar hợp lệ liên tiếp, $\approx 0{,}48\text{ s}$):** Kênh Sonar sạch (`is_unclipped = 1`, $\mathrm{PSR}_k > \mathrm{PSR}_{\min}$) nhưng liên tục vi phạm cổng thống kê $r_{\text{acou},k}^2 / S_k > \gamma_{\chi^2}$ với cùng dấu và độ lệch khoảng cách ổn định ($|\Delta \hat{d}| < 5\text{ cm}$ giữa các xung liên tiếp).
*   **Bùng nổ phần dư chuẩn hóa ($N_{\text{fail,kf}} = 3$ khung khóa liên tiếp):** Chỉ số phần dư chuẩn hóa trung bình trên bậc tự do (tính trên tập inlier sau gating khi $N_{\text{dof}} > 0$) vượt ngưỡng $\chi^2_{\text{dof}} = \frac{1}{N_{\text{dof}}}\sum \|\mathbf{r}\|_{\boldsymbol{\Sigma}}^2 > \tau_{\text{reset}}$.

Khi kích hoạt **Partial Reset**, hệ thống giữ nguyên trạng thái động học hiện tại $(\mathbf{R}_k, \mathbf{p}_k, \mathbf{v}_k, \mathbf{b}_g, \mathbf{b}_a)$ và độ lệch đồng hồ $\delta t$ đã hội tụ, xóa bỏ mọi nhân tử gắn với mặt phẳng cũ $\pi_{\text{cũ}}$ cùng các khối liên kết với $\pi_{\text{cũ}}$ trong nhân tử tiên nghiệm biên hóa, đồng thời **dựng lại ngay nhân tử neo (anchor prior)** cho gauge hiện tại $(\mathbf{p}_k, \psi_k)$ và các trạng thái đã hội tụ $(\mathbf{v}_k, \mathbf{b}_{g,k}, \mathbf{b}_{a,k}, \delta t)$ từ khối hiệp phương sai biên trước khi reset (ngăn Hessian mất hạng sau reset), rồi gọi lại quy trình khởi tạo $\pi_0$ tại khung hiện tại.

---

## 5. Lõi Ước lượng Sliding-Window Factor Graph (SWF) trên $\mathrm{SE}(3)$

Bộ giải SWF thực hiện ước lượng cực đại hậu nghiệm (MAP) trên cửa sổ trượt gồm $W \in \{5, 8, 10, 15\}$ khung khóa (cấu hình chuẩn $W = 10$, tổng số chiều nhiễu loạn $\dim(\delta\mathcal{X}) = 15W + 4 = 154$) nhằm tối ưu lại đồng thời cả quỹ đạo, mặt phẳng tường và độ lệch đồng hồ:

$$\hat{\mathcal{X}} = \arg\min_{\mathcal{X}} \left\{ \left\|\mathbf{r}_p(\mathcal{X})\right\|_2^2 + \sum_{(i,j)\in\mathcal{B}} \left\|\mathbf{r}_{\text{imu}, ij}(\mathcal{X})\right\|_{\boldsymbol{\Sigma}_{\text{imu}, ij}}^2 + \sum_{(i,j,l)\in\mathcal{V}} \rho_H\!\left(\left\|\mathbf{r}_{\text{vis}, ij}^l(\mathcal{X})\right\|_{\boldsymbol{\Sigma}_{\text{vis}, l}}^2\right) + \sum_{k\in\mathcal{A}} \rho_C\!\left(\frac{r_{\text{acou}, k}(\mathcal{X})^2}{\sigma_{\text{acou}, k}^2}\right) \right\}$$

### 5.1. Liên kết dữ liệu đa đường và Hàm mất mát bền vững

Để ngăn các đỉnh phản xạ ký sinh từ bàn ghế hoặc trần nhà lọt vào đồ thị nhân tử, mỗi tập ứng viên $\{(\hat{\tau}_{k,j}, \mathrm{PSR}_{k,j}, \hat{v}_{r,k,j})\}$ (tối đa $J_{\max} = 8$ ứng viên từ OS-CFAR của Module A) phải đi qua cổng lọc **Motion-Guided Ellipsoidal Gating**. Ứng viên $j$ chỉ được chấp nhận nếu thỏa mãn khoảng cách Mahalanobis so với dự đoán trạng thái hiện tại:

$$\frac{r_{\text{acou}, k, j}^2}{S_{k,j}} \le \gamma_{\chi^2}, \qquad S_{k,j} = \mathbf{J}_{\text{acou}, k}\mathbf{P}_k \mathbf{J}_{\text{acou}, k}^\top + \sigma_{\text{acou}, k, j}^2$$

trong đó $\mathbf{P}_k$ là hiệp phương sai dự đoán của khối $(\mathbf{x}_k, \pi, \delta t)$ được lan truyền từ hiệp phương sai biên của chu kỳ SWF trước qua tích phân trước IMU. Đồng thời:
- **Kiểm tra nhất quán vận tốc hướng tâm & biến thiên độ trễ (`ADR-002 §1 & §3`):** Với quy ước $\mathbf{n}$ hướng từ phòng vào tường, vận tốc hướng tâm tiến vào tường là $v_r = -\dot{d}_\perp = +\mathbf{n}^\top \mathbf{v}_k$ (cùng dấu với tốc độ giãn ảnh `expansion_rate_s_inv` $\alpha_z$ từ Module B và Doppler $\hat{v}_r$ từ Module A), còn tốc độ biến thiên độ trễ lý thuyết là $\dot{\tau} = \frac{2\dot{d}_\perp}{c} = -\frac{2\mathbf{n}^\top \mathbf{v}_k}{c} = -\frac{2 v_r}{c}$. Khi thiết bị đang di chuyển vượt vùng chết ($|v_r| > v_{\text{sign,th}} = 0{,}05\text{ m/s}$), dấu biến thiên độ trễ giữa các chu kỳ liên tiếp $\operatorname{sign}(\Delta\hat{\tau}_{k,j})$ phải khớp $\operatorname{sign}(-\mathbf{n}^\top \mathbf{v}_k) = \operatorname{sign}(-v_r)$, đồng thời ước lượng Doppler từ Module A phải nhất quán trong cổng $|\hat{v}_{r,k,j} - \mathbf{n}^\top \mathbf{v}_k| \le v_{\text{doppler,gate}}$. (Khi $|v_r| \le v_{\text{sign,th}}$, bỏ qua kiểm tra dấu $\Delta\hat{\tau}$ để tránh nhiễu tĩnh loại oan 50% mẫu.)
- **Quy tắc chọn ứng viên (Tie-Breaking):** Nếu nhiều ứng viên cùng lọt cổng, chọn duy nhất ứng viên cực tiểu hóa năng lượng âm log-hợp lý $\frac{1}{2}\ln S_{k,j} + \frac{r_{\text{acou},k,j}^2}{2 S_{k,j}}$ (tương đương cực tiểu khoảng cách Mahalanobis khi $\mathrm{PSR}$ tương đương).

Đối với các mẫu lọt cổng, áp dụng hàm mất mát Huber $\rho_H(s)$ (với ngưỡng $\delta_H$) cho phần dư thị giác và hàm mất mát Cauchy đuôi nặng $\rho_C(s) = \delta_C^2 \ln(1 + s/\delta_C^2)$ (với tham số thang $\delta_C$, phân biệt với vận tốc âm thanh $c_0$) cho phần dư âm thanh theo phương pháp bình phương tối thiểu trọng số lặp **IRLS** ($\mathbf{W}_{\text{eff}} = \rho'(s)\boldsymbol{\Sigma}^{-1}$, với $\rho'_H(s) = \min(1, \delta_H/\sqrt{s})$ và $\rho'_C(s) = (1 + s/\delta_C^2)^{-1}$), đảm bảo ma trận Gauss–Newton luôn nửa xác định dương và khớp số học tuyệt đối giữa Python và C++17.

### 5.2. Tối ưu Levenberg–Marquardt và Biên hóa Schur Complement (FEJ)

Tại mỗi vòng lặp tối ưu, hệ thống tích lũy ma trận thông tin $\mathbf{H} = \mathbf{J}^\top \mathbf{W}_{\text{eff}} \mathbf{J}$ và vector gradient $\mathbf{g} = \mathbf{J}^\top \mathbf{W}_{\text{eff}} \mathbf{r}$, rồi giải hệ phương trình chuẩn với **damping LM có sàn** (ngăn suy biến khi đường chéo có phần tử bằng 0 trên các hướng yếu quan sát):

$$\left(\mathbf{H} + \lambda \max\!\left(\operatorname{diag}(\mathbf{H}),\, \epsilon_{\text{damp}}\right)\right)\delta\mathcal{X} = -\mathbf{g}, \qquad \hat{\mathcal{X}} \leftarrow \hat{\mathcal{X}} \oplus \delta\mathcal{X}$$

Bước cập nhật chỉ được chấp nhận khi hàm mục tiêu bền vững $F(\hat{\mathcal{X}} \oplus \delta\mathcal{X}) < F(\hat{\mathcal{X}})$ (điều chỉnh $\lambda$ theo tỉ số lợi ích gain ratio chuẩn Levenberg–Marquardt); vòng lặp dừng khi $\|\delta\mathcal{X}\| < \varepsilon$ hoặc đạt tối đa `3–5` vòng lặp. Về bộ giải tuyến tính trên Eigen: với $W = 10$ ($\dim(\delta\mathcal{X}) = 154$), ma trận Hessian có kích thước cố định nhỏ ($\approx 190\text{ KB}$ ở `double`) và thường bị lấp đầy (dense) bởi nhân tử tiên nghiệm biên hóa $\mathbf{\Lambda}_p$ cùng biến toàn cục $(\pi, \delta t)$; do đó sử dụng **`Eigen::LDLT` trên ma trận dense cấp phát tĩnh trước sau `Init()`** vừa nhanh hơn (`~0,1–0,3 ms/lần giải`), vừa đảm bảo **zero heap allocation** trong vòng lặp nóng (còn nếu cấu hình cặp thị giác chỉ nối khung liên tiếp $(k-1, k)$ thì có thể khai thác cấu trúc mũi tên/dải hẹp $O(W \cdot 15^3)$).

Khi cửa sổ đạt đủ $W$ khung khóa và có khung mới tiến vào, áp dụng hai chiến lược biên hóa chuẩn:
- **`MARGIN_OLD` (khung kế cuối là khung khóa):** Gom khung khóa cũ nhất $\mathcal{X}_m = \{\mathbf{x}_0\}$ cùng toàn bộ nhân tử nối với nó (giữ nguyên trọng số IRLS $\mathbf{W}_{\text{eff}}$ của các nhân tử bền vững để ngoại lai không đầu độc tiên nghiệm) và tập biến giữ lại liên kết $\mathcal{X}_r$, tuyến tính hóa quanh điểm chốt $\bar{\mathcal{X}}$ thành hệ chuẩn:
- **`MARGIN_SECOND_NEW` (khung kế cuối không phải khung khóa):** Loại bỏ các nhân tử thị giác và Sonar gắn trực tiếp vào khung kế cuối $\mathbf{x}_{W-2}$, đồng thời nối tiếp (re-chain) tích phân trước IMU từ $\mathbf{x}_{W-3}$ thẳng sang $\mathbf{x}_{W-1}$ để giữ kích thước cửa sổ ở đúng $W$ và tránh tích lũy độ mờ biên hóa khi đứng yên.

$$\begin{bmatrix} \mathbf{\Lambda}_{mm} & \mathbf{\Lambda}_{mr} \\ \mathbf{\Lambda}_{rm} & \mathbf{\Lambda}_{rr} \end{bmatrix} \begin{bmatrix} \delta\mathcal{X}_m \\ \delta\mathcal{X}_r \end{bmatrix} = -\begin{bmatrix} \mathbf{g}_m \\ \mathbf{g}_r \end{bmatrix}$$

Phép bù Schur (Schur Complement) khử $\delta\mathcal{X}_m$ để thu gọn kích thước bài toán về $O(1)$:

$$\mathbf{\Lambda}_p = \mathbf{\Lambda}_{rr} - \mathbf{\Lambda}_{rm}\mathbf{\Lambda}_{mm}^{-1}\mathbf{\Lambda}_{mr}, \qquad \mathbf{g}_p = \mathbf{g}_r - \mathbf{\Lambda}_{rm}\mathbf{\Lambda}_{mm}^{-1}\mathbf{g}_m$$

Sau khi ép đối xứng số học $\mathbf{\Lambda}_p \leftarrow \frac{1}{2}(\mathbf{\Lambda}_p + \mathbf{\Lambda}_p^\top)$, hệ thống phân rã trị riêng đối xứng $\mathbf{\Lambda}_p = \mathbf{U}\mathbf{\Sigma}\mathbf{U}^\top$, đặt $\sigma_i = 0$ và $(\mathbf{\Sigma}^{+1/2})_{ii} = 0$ với mọi trị riêng $\sigma_i < \varepsilon_{\text{svd}}$ để bảo toàn không gian nhân bất biến, và dựng lại nhân tử tiên nghiệm tuân thủ quy tắc **First-Estimates Jacobian (FEJ)** chặt chẽ theo Hesch et al. (2014):

$$\mathbf{H}_p = \mathbf{\Sigma}^{1/2}\mathbf{U}^\top, \qquad \mathbf{r}_{p,0} = \mathbf{\Sigma}^{+1/2}\mathbf{U}^\top \mathbf{g}_p, \qquad \mathbf{r}_p(\hat{\mathcal{X}}_r) = \mathbf{r}_{p,0} + \mathbf{H}_p\!\left(\hat{\mathcal{X}}_r \ominus \bar{\mathcal{X}}_r\right)$$

Theo chuẩn FEJ chặt chẽ, mọi biến trạng thái $\mathbf{x}_j \in \mathcal{X}_r$ đã bị khóa vào nhân tử tiên nghiệm biên hóa đều lưu điểm tuyến tính hóa đầu tiên $\bar{\mathbf{x}}_j$: không chỉ $\mathbf{H}_p$ được giữ cố định, mà các khối Jacobian của các nhân tử còn lại (IMU/thị giác/âm thanh) liên kết với $\mathbf{x}_j$ trong các lần biên hóa và tối ưu kế tiếp cũng được đánh giá tại $\bar{\mathbf{x}}_j$ (trong khi phần dư $\mathbf{r}$ vẫn đánh giá tại ước lượng hiện hành $\hat{\mathbf{x}}_j$), ngăn tuyệt đối việc sinh thông tin giả dọc trục xoay quanh trọng trường.

---

## 6. Khai triển Ma trận Jacobian Giải tích

Toàn bộ các khối Jacobian trong Module C được khai triển giải tích nhất quán theo quy ước nhiễu loạn phải trên đa tạp ở Mục 2 để đảm bảo tốc độ tính toán trên C++17 NDK (tránh chi phí auto-differentiation) và phục vụ tính trực tiếp ma trận thông tin Fisher. Ký hiệu $[\mathbf{a}]_\times$ là ma trận phản đối xứng của vector $\mathbf{a} \in \mathbb{R}^3$.

### 6.1. Jacobian phần dư âm thanh

Đặt $\Delta t_{\text{eff}} = (t_{\text{sonar}} - t_k) + \delta t$, $\hat{\boldsymbol{\omega}}_k = \tilde{\boldsymbol{\omega}}_k - \mathbf{b}_{g,k}$, $\mathbf{R}_{\delta t} = \operatorname{Exp}(\hat{\boldsymbol{\omega}}_k \Delta t_{\text{eff}})$, $\mathbf{R}_a = \mathbf{R}_k \mathbf{R}_{\delta t}$, ma trận phản xạ gương $\mathbf{M}_\pi = \mathbf{I} - 2\mathbf{n}\mathbf{n}^\top$, vector đường truyền ảnh ảo $\mathbf{q} = \mathbf{M}_\pi \mathbf{s}(t_a) - \mathbf{m}(t_a) + 2d\mathbf{n}$ và vector đơn vị $\mathbf{e}_q = \mathbf{q}/\|\mathbf{q}\|_2$. Với vận tốc tức thời của loa và micro tại $t_a$ là $\dot{\mathbf{s}} = \mathbf{v}_k + \mathbf{R}_a[\hat{\boldsymbol{\omega}}_k]_\times \mathbf{p}_{Bs}$ và $\dot{\mathbf{m}} = \mathbf{v}_k + \mathbf{R}_a[\hat{\boldsymbol{\omega}}_k]_\times \mathbf{p}_{Bm}$, toàn bộ các khối đạo hàm giải tích chính xác của $r_{\text{acou},k}$ (khớp sai phân hữu hạn $< 10^{-10}$) lần lượt là:

$$\frac{\partial r_{\text{acou}, k}}{\partial \mathbf{p}_k} = \frac{2}{c}(\mathbf{e}_q^\top \mathbf{n})\mathbf{n}^\top, \qquad \frac{\partial r_{\text{acou}, k}}{\partial \mathbf{v}_k} = \frac{2\Delta t_{\text{eff}}}{c}(\mathbf{e}_q^\top \mathbf{n})\mathbf{n}^\top, \qquad \frac{\partial r_{\text{acou}, k}}{\partial d} = -\frac{2}{c}(\mathbf{e}_q^\top \mathbf{n})$$

$$\frac{\partial r_{\text{acou}, k}}{\partial \delta\boldsymbol{\phi}_k} = \frac{1}{c}\mathbf{e}_q^\top\!\left(\mathbf{M}_\pi \mathbf{R}_k[\mathbf{R}_{\delta t}\mathbf{p}_{Bs}]_\times - \mathbf{R}_k[\mathbf{R}_{\delta t}\mathbf{p}_{Bm}]_\times\right), \qquad \frac{\partial r_{\text{acou}, k}}{\partial \delta t} = -\frac{1}{c}\mathbf{e}_q^\top\!\left(\mathbf{M}_\pi \dot{\mathbf{s}} - \dot{\mathbf{m}}\right)$$

$$\frac{\partial r_{\text{acou}, k}}{\partial \mathbf{b}_{g,k}} = -\frac{\Delta t_{\text{eff}}}{c}\mathbf{e}_q^\top\!\left(\mathbf{M}_\pi \mathbf{R}_a[\mathbf{p}_{Bs}]_\times - \mathbf{R}_a[\mathbf{p}_{Bm}]_\times\right)\mathbf{J}_r(\hat{\boldsymbol{\omega}}_k \Delta t_{\text{eff}})$$

$$\frac{\partial r_{\text{acou}, k}}{\partial \delta\boldsymbol{\xi}_\pi} = -\frac{2}{c}\mathbf{e}_q^\top\!\left[(d - \mathbf{n}^\top \mathbf{s}(t_a))\mathbf{I} - \mathbf{n}\mathbf{s}(t_a)^\top\right]\mathbf{B}_{\mathbf{n}}$$

### 6.2. Jacobian phần dư thị giác

Biểu diễn phép chiếu Homography tương đương qua giao điểm 3D của tia nhìn $\mathbf{v}_i = \mathbf{R}_{C_i}\bar{\mathbf{u}}_i^l$ với mặt phẳng tường $\pi$: $Z_i = \frac{d - \mathbf{n}^\top \mathbf{p}_{C_i}}{\mathbf{n}^\top \mathbf{v}_i}$, $\mathbf{P}_W = \mathbf{p}_{C_i} + Z_i \mathbf{v}_i$, $\mathbf{P}_{C_j} = \mathbf{R}_{C_j}^\top(\mathbf{P}_W - \mathbf{p}_{C_j})$, $\mathbf{P}_{B_i} = \mathbf{p}_{BC} + Z_i \mathbf{R}_{BC}\bar{\mathbf{u}}_i^l$ và ma trận chiếu xiên $\mathbf{\Pi}_i = \mathbf{I} - \frac{\mathbf{v}_i \mathbf{n}^\top}{\mathbf{n}^\top \mathbf{v}_i}$. Khi đó $\frac{\partial \mathbf{r}_{\text{vis}}}{\partial \delta\mathcal{X}} = -\mathbf{J}_{\text{proj}}(\mathbf{P}_{C_j})\frac{\partial \mathbf{P}_{C_j}}{\partial \delta\mathcal{X}}$ với $\mathbf{J}_{\text{proj}}([a,b,c]^\top) = \frac{1}{c}\begin{bmatrix} 1 & 0 & -a/c \\ 0 & 1 & -b/c \end{bmatrix}$ và các khối đạo hàm của $\mathbf{P}_{C_j}$:

$$\frac{\partial \mathbf{P}_{C_j}}{\partial \mathbf{p}_j} = -\mathbf{R}_{C_j}^\top, \qquad \frac{\partial \mathbf{P}_{C_j}}{\partial \delta\boldsymbol{\phi}_j} = \mathbf{R}_{BC}^\top\!\left[\mathbf{R}_j^\top(\mathbf{P}_W - \mathbf{p}_j)\right]_\times$$

$$\frac{\partial \mathbf{P}_{C_j}}{\partial \mathbf{p}_i} = \mathbf{R}_{C_j}^\top \mathbf{\Pi}_i, \qquad \frac{\partial \mathbf{P}_{C_j}}{\partial \delta\boldsymbol{\phi}_i} = -\mathbf{R}_{C_j}^\top \mathbf{\Pi}_i \mathbf{R}_i [\mathbf{P}_{B_i}]_\times$$

$$\frac{\partial \mathbf{P}_{C_j}}{\partial d} = \frac{\mathbf{R}_{C_j}^\top \mathbf{v}_i}{\mathbf{n}^\top \mathbf{v}_i}, \qquad \frac{\partial \mathbf{P}_{C_j}}{\partial \delta\boldsymbol{\xi}_\pi} = -\frac{(\mathbf{R}_{C_j}^\top \mathbf{v}_i)\mathbf{P}_W^\top \mathbf{B}_{\mathbf{n}}}{\mathbf{n}^\top \mathbf{v}_i}$$

### 6.3. Jacobian phần dư quán tính

Áp dụng đạo hàm giải tích trên $\mathrm{SO}(3)$ với Jacobian nghịch đảo phải $\mathbf{J}_r^{-1}(\cdot)$ và quy đổi sang nhiễu loạn vị trí Euclid $(\delta\mathbf{p}_i, \delta\mathbf{p}_j)$:

$$\frac{\partial \mathbf{r}_{\Delta\mathbf{R}}}{\partial \delta\boldsymbol{\phi}_i} = -\mathbf{J}_r^{-1}(\mathbf{r}_{\Delta\mathbf{R}})\mathbf{R}_j^\top \mathbf{R}_i, \qquad \frac{\partial \mathbf{r}_{\Delta\mathbf{R}}}{\partial \delta\boldsymbol{\phi}_j} = \mathbf{J}_r^{-1}(\mathbf{r}_{\Delta\mathbf{R}})$$

$$\frac{\partial \mathbf{r}_{\Delta\mathbf{v}}}{\partial \delta\boldsymbol{\phi}_i} = \left[\mathbf{R}_i^\top(\mathbf{v}_j - \mathbf{v}_i - \mathbf{g}^W \Delta t_{ij})\right]_\times, \qquad \frac{\partial \mathbf{r}_{\Delta\mathbf{v}}}{\partial \delta\mathbf{v}_i} = -\mathbf{R}_i^\top, \qquad \frac{\partial \mathbf{r}_{\Delta\mathbf{v}}}{\partial \delta\mathbf{v}_j} = \mathbf{R}_i^\top$$

$$\frac{\partial \mathbf{r}_{\Delta\mathbf{p}}}{\partial \delta\boldsymbol{\phi}_i} = \left[\mathbf{R}_i^\top\!\left(\mathbf{p}_j - \mathbf{p}_i - \mathbf{v}_i\Delta t_{ij} - \tfrac{1}{2}\mathbf{g}^W\Delta t_{ij}^2\right)\right]_\times, \qquad \frac{\partial \mathbf{r}_{\Delta\mathbf{p}}}{\partial \delta\mathbf{p}_i} = -\mathbf{R}_i^\top, \qquad \frac{\partial \mathbf{r}_{\Delta\mathbf{p}}}{\partial \delta\mathbf{p}_j} = \mathbf{R}_i^\top, \qquad \frac{\partial \mathbf{r}_{\Delta\mathbf{p}}}{\partial \delta\mathbf{v}_i} = -\mathbf{R}_i^\top \Delta t_{ij}$$

Các khối đạo hàm theo bias $(\delta\mathbf{b}_{g,i}, \delta\mathbf{b}_{a,i})$ sử dụng trực tiếp các ma trận Jacobian hiệu chỉnh hậu nghiệm $(-\mathbf{J}_{\Delta\mathbf{v}}^{\mathbf{b}_g}, -\mathbf{J}_{\Delta\mathbf{v}}^{\mathbf{b}_a}, -\mathbf{J}_{\Delta\mathbf{p}}^{\mathbf{b}_g}, -\mathbf{J}_{\Delta\mathbf{p}}^{\mathbf{b}_a})$ từ Module B và $\frac{\partial \mathbf{r}_{\Delta\mathbf{R}}}{\partial \delta\mathbf{b}_{g,i}} = -\mathbf{J}_r^{-1}(\mathbf{r}_{\Delta\mathbf{R}})\operatorname{Exp}(\mathbf{r}_{\Delta\mathbf{R}})^\top \mathbf{J}_r(\mathbf{J}_{\Delta\mathbf{R}}^{\mathbf{b}_g}\delta\mathbf{b}_{g,i})\mathbf{J}_{\Delta\mathbf{R}}^{\mathbf{b}_g}$.

---

## 7. Phân tích Tính Quan sát được, Tính Nhất quán và Cận Sai số Lý thuyết

### 7.1. Tính quan sát được và tính bổ trợ qua ma trận thông tin Fisher

Trong hệ VINS thuần túy (camera + IMU) theo phân tích của Hesch và cộng sự, hệ tồn tại đúng bốn hướng không quan sát được gồm ba bậc tự do tịnh tiến toàn cục và một bậc tự do xoay quanh vector trọng trường $\mathbf{g}^W$. Khi bổ sung mặt phẳng tường $\pi = (\mathbf{n}, d)$ và nhân tử Sonar $r_{\text{acou}}$, bốn bậc tự do gauge toàn cục này vẫn tồn tại trên hệ tọa độ tuyệt đối $\{W\}$ (tịnh tiến chung $\Delta\mathbf{p}$ cùng $\Delta d = \mathbf{n}^\top \Delta\mathbf{p}$ và xoay yaw chung quanh $\mathbf{g}^W$ bảo toàn mọi phần dư), nên cần nhân tử khóa gauge ban đầu và quy tắc FEJ để giữ nguyên không gian nhân 4 chiều này. Tuy nhiên, **mọi đại lượng tương đối cốt lõi** — đặc biệt là khoảng cách vuông góc $d_{\perp,k}$ — đều trở nên quan sát được:

*   **Khả năng quan sát tỉ lệ mét tuyệt đối và chặn trôi IMU:** Khoảng cách tương đối $d_{\perp,k}$ quan sát được ngay cả khi thiếu gia tốc lớn hoặc thiếu vân ảnh nhờ $\partial r_{\text{acou}} / \partial d = -\frac{2}{c}(\mathbf{e}_q^\top \mathbf{n}) \neq 0$ (tách biệt với gauge khi $\mathbf{p}_0$ đã khóa). Với sai lệch ước lượng góc nghiêng $\delta\phi = 1^\circ \approx 0{,}0175\text{ rad}$, thành phần trọng trường lọt vào gia tốc tịnh tiến là $\delta a = g\sin(\delta\phi) \approx 0{,}171\text{ m/s}^2$; nếu không có mỏ neo tuyệt đối, tích phân kép $\Delta p(t) = \frac{1}{2}\delta a\,t^2$ sẽ phân kỳ tới `2,14 m` sau `5,0 s`, trong khi khi được neo bởi nhân tử Sonar ở nhịp thực tế **`6,25 Hz`** ($\Delta t = 0{,}16\text{ s}$, nằm trong dải `5–10 Hz`), sai số trôi giữa các nhịp bị chặn chặt ở mức **`2,19 mm`** (`0,85–3,4 mm` trong dải `5–10 Hz`).
*   **Điều kiện chuyển động trên tường trắng trơn ($\mathbf{I}_{\text{vis}} = \mathbf{0}$):** Theo quy ước `ADR-002 §1` ($\mathbf{e}_q = +\mathbf{n}$ với loa–micro đồng vị trí), đạo hàm riêng theo độ lệch đồng hồ là $\frac{\partial r_{\text{acou}}}{\partial \delta t} \approx +\frac{2\mathbf{n}^\top \mathbf{v}_k}{c} = +\frac{2 v_r}{c}$. Điều kiện cần để ma trận thông tin có hạng đầy đủ trên bộ biến quan sát được $(d_\perp, \mathbf{n}_C, \delta t)$ là quỹ đạo cửa sổ trượt phải có chuyển động tịnh tiến biến thiên khác 0 theo phương $\mathbf{n}$ (nhằm tách $\delta t$ khỏi $d_\perp$) và theo hai phương vuông góc với $\mathbf{n}$ (nhằm xác định pháp tuyến $\mathbf{n}$ qua hình học nguồn ảnh).
*   **Tính bổ trợ trong hai trạng thái suy biến cực đoan:** Xét ma trận thông tin tổng hợp $\mathbf{I}(\boldsymbol{\theta}) = \mathbf{I}_{\text{vis}} + \mathbf{I}_{\text{acou}} + \mathbf{I}_{\text{imu}} + \mathbf{I}_{\text{prior}}$. Khi gặp tường trắng trơn ($\lambda_{\min}(\mathbf{M}_l) \to 0 \implies \mathbf{I}_{\text{vis}} \to \mathbf{0}$), ma trận $\mathbf{I}_{\text{acou}}$ đóng góp giá trị dương chặt $\frac{4\cos^2\theta}{c^2\sigma_{\text{acou}}^2}$ trên hướng $d_\perp$, giữ phương sai ước lượng $\mathrm{Var}(\hat{d}_{\perp,k})$ hữu hạn. Ngược lại, khi gặp phòng ồn gây clipping hoặc tường hút âm (`is_unclipped = 0` hoặc $\mathrm{PSR}_k < \mathrm{PSR}_{\min} \implies \mathbf{I}_{\text{acou}} = \mathbf{0}$), cụm $\mathbf{I}_{\text{vis}} + \mathbf{I}_{\text{imu}} + \mathbf{I}_{\text{prior}}$ duy trì tính xác định dương trên khoảng cách tường thông qua ràng buộc Homography kết hợp tỉ lệ mét lưu giữ trong $\mathbf{I}_{\text{prior}}$.

### 7.2. Cận dưới Cramér–Rao (CRLB) và Cận Ziv–Zakai (ZZB)

Do nhiễu đo giữa các kênh độc lập có điều kiện, ma trận thông tin Fisher tổng hợp có tính cộng tuyến tính và xác lập cận dưới Cramér–Rao cho hiệp phương sai ước lượng (và cho khoảng cách bất biến gauge $d_{\perp,k}$ qua $\mathrm{CRLB}_{d,k} = \mathbf{J}_{d_{\perp,k}} \mathbf{I}(\boldsymbol{\theta})^{+} \mathbf{J}_{d_{\perp,k}}^\top$):

$$\mathbf{I}(\boldsymbol{\theta}) = \mathbf{I}_{\text{vis}}(\boldsymbol{\theta}) + \mathbf{I}_{\text{acou}}(\boldsymbol{\theta}) + \mathbf{I}_{\text{imu}}(\boldsymbol{\theta}) + \mathbf{I}_{\text{prior}}(\boldsymbol{\theta}), \qquad \mathbf{C}_{\hat{\boldsymbol{\theta}}} \succeq \mathbf{I}(\boldsymbol{\theta})^{-1}$$

Đối với kênh Sonar sử dụng xung thực LFM Chirp có phổ $S(f)$ trong nhiễu trắng AWGN ở vùng SNR cao, phương sai ước lượng độ trễ $\hat{\tau}$ bị chặn dưới bởi cận CRLB với $\chi_{\text{out}}$ là SNR đầu ra bộ lọc phối hợp và **băng thông hiệu dụng bình phương trung bình** $\beta_{\text{rms}}$ tính trực tiếp từ phổ thực của xung phát có cửa sổ:

$$\beta_{\text{rms}} = \sqrt{\frac{\int (f - \bar{f})^2 |S(f)|^2\,df}{\int |S(f)|^2\,df}}$$

*(Lưu ý thực nghiệm quan trọng: $\beta_{\text{rms}} = B/\sqrt{12} \approx 1154{,}7\text{ Hz}$ chỉ đúng cho xung LFM cửa sổ chữ nhật phổ phẳng; với xung LFM **cửa sổ Hann** `16–20 kHz, 40 ms` của Module A/D, tính trực tiếp từ phổ cho $\beta_{\text{rms}} = 565{,}68\text{ Hz} \approx 0{,}49\,B/\sqrt{12}$, tức $\sigma_{d,\text{CRLB}}$ thực tế lớn gấp $2{,}04\times$ so với công thức chữ nhật.)*

Trên toàn miền SNR bao gồm vùng SNR thấp xuất hiện hiện tượng nhảy đỉnh giả, cận dưới chặt hơn là cận Ziv–Zakai (ZZB) theo Bell et al. (1997) sử dụng **hàm Gamma khuyết dưới chuẩn hóa** $P\!\left(\frac{3}{2}, z\right) = \frac{\gamma(3/2, z)}{\Gamma(3/2)} = \frac{1}{\Gamma(3/2)}\int_0^z t^{1/2} e^{-t}\,dt$ (`scipy.special.gammainc(1.5, z)`, **không** dùng upper incomplete gamma $\Gamma(3/2, z)$ vốn tiến về 0 ở SNR cao):

$$\sigma_{\hat{\tau}, \text{CRLB}}^2 \ge \frac{1}{4\pi^2 \chi_{\text{out}} \beta_{\text{rms}}^2}, \qquad \sigma_{\hat{\tau}, \text{ZZB}}^2 \ge \frac{T_{\text{gate}}^2}{12}\operatorname{erfc}\!\left(\sqrt{\frac{\chi_{\text{out}}}{4}}\right) + \frac{1}{4\pi^2 \chi_{\text{out}} \beta_{\text{rms}}^2}\,P\!\left(\frac{3}{2},\, \frac{\chi_{\text{out}}}{4}\right)$$

Phương trình ZZB đảm bảo $\sigma_{\hat{\tau},\text{ZZB}}^2 \to \sigma_{\hat{\tau},\text{CRLB}}^2$ khi $\chi_{\text{out}} \to \infty$ và chứng minh hai vai trò định lượng của kiến trúc hợp nhất: nhánh Visual–Inertial vừa cộng thêm hạng dương $\mathbf{I}_{\text{vis}} + \mathbf{I}_{\text{imu}}$ vào FIM, vừa thu hẹp trực tiếp độ rộng cửa sổ cổng tìm kiếm $T_{\text{gate}}$, làm suy giảm mạnh số hạng sai số tiên nghiệm ở miền SNR thấp.

---

## 8. Mô hình Đối chứng Nội bộ: Adaptive Error-State EKF (ESKF)

Để làm mốc đối chứng trực tiếp (Baseline B4) đánh giá sự đánh đổi giữa độ chính xác và chi phí tính toán của lõi SWF trên cùng dữ liệu đầu vào, Module C triển khai song song bộ lọc **Adaptive ESKF** trên không gian trạng thái đơn khung $\mathbf{x}_k = \{\mathbf{R}_k, \mathbf{p}_k, \mathbf{v}_k, \mathbf{b}_g, \mathbf{b}_a, \mathbf{n}, d, \delta t\}$ với vector sai số tiếp tuyến 19 chiều $\delta\mathbf{x}_k \in \mathbb{R}^{19}$. Bộ lọc dùng chung các khối Jacobian đo ở Mục 6, cùng cổng Mahalanobis gating và quy tắc cập nhật phương sai nhiễu thích nghi $\mathbf{R}_k$ (theo PSR, `is_unclipped`, Structure Tensor và nhân trọng số bền vững IRLS $\rho'(s)^{-1}$ khi phát hiện phần dư lớn):

1.  **Bước dự đoán theo IMU:** Tích phân trạng thái danh định $\check{\mathbf{x}}_k = f(\hat{\mathbf{x}}_{k-1}, \tilde{\boldsymbol{\omega}}, \tilde{\mathbf{a}})$ (trong đó $\mathbf{n}, d, \delta t$ giữ động học hằng $\dot{\mathbf{n}} = \mathbf{0}, \dot{d} = 0, \dot{\delta t} = \eta_{\delta t}$) và lan truyền hiệp phương sai $\check{\mathbf{P}}_k = \mathbf{F}_{k-1}\hat{\mathbf{P}}_{k-1}\mathbf{F}_{k-1}^\top + \mathbf{G}_{k-1}\mathbf{Q}_d \mathbf{G}_{k-1}^\top$ với khối chuyển trạng thái $\mathbf{F}_{k-1} \in \mathbb{R}^{19\times 19}$ (đồng nhất $\mathbf{I}_4$ trên khối $(\delta\boldsymbol{\xi}_\pi, \delta d, \delta t)$).
2.  **Nhân bản ngẫu nhiên (Stochastic Cloning) cho cập nhật thị giác hai khung:** Vì phần dư Homography $\mathbf{r}_{\text{vis},ij}^l$ ở Mục 3.2 phụ thuộc đồng thời hai khung $(\mathbf{x}_i, \mathbf{x}_j)$, khi chọn khung tham chiếu $i$, ESKF nhân bản tư thế $(\mathbf{R}_i, \mathbf{p}_i)$ vào trạng thái mở rộng tạm thời 25 chiều ($\delta\mathbf{x}_{\text{aug}} \in \mathbb{R}^{25}$) kèm chéo hiệp phương sai chính xác. Khi tới khung $j$, thực hiện cập nhật đo bằng toàn bộ Jacobian §6.2 trên trạng thái 25 chiều rồi biên hóa trực tiếp (bỏ hàng/cột của clone $i$) để quay về 19 chiều mà không làm mất tương quan chéo.
3.  **Bước cập nhật trên đa tạp theo dạng Joseph và Phép đặt lại sai số (ESKF Reset):**

$$\mathbf{S}_k = \mathbf{H}_k \check{\mathbf{P}}_k \mathbf{H}_k^\top + \mathbf{R}_k, \qquad \mathbf{K}_k = \check{\mathbf{P}}_k \mathbf{H}_k^\top \mathbf{S}_k^{-1}$$

$$\delta\mathbf{x}_k = \mathbf{K}_k \mathbf{e}_k, \qquad \hat{\mathbf{x}}_k = \check{\mathbf{x}}_k \oplus \delta\mathbf{x}_k, \qquad \hat{\mathbf{P}}_k = \mathbf{G}_{\text{reset}}\left[(\mathbf{I} - \mathbf{K}_k \mathbf{H}_k)\check{\mathbf{P}}_k(\mathbf{I} - \mathbf{K}_k \mathbf{H}_k)^\top + \mathbf{K}_k \mathbf{R}_k \mathbf{K}_k^\top\right]\mathbf{G}_{\text{reset}}^\top$$

trong đó $\mathbf{G}_{\text{reset}}$ là ma trận Jacobian đặt lại trên không gian tiếp tuyến $\mathrm{SO}(3)$ ($\mathbf{I}_3 - \frac{1}{2}[\delta\boldsymbol{\phi}_k]_\times$) và vận chuyển song song trên $\mathbb{S}^2$ nhằm bảo toàn tính đối xứng xác định dương và nhất quán hiệp phương sai.

---

## 9. Bảng Cấu hình Tham số Chuẩn, Lộ trình Triển khai và Tiêu chí Nghiệm thu

### 9.1. Bảng tham số cấu hình định kiểu (`SwfConfig` / `EskfConfig`)

Tuân thủ nguyên tắc không sử dụng hằng số ẩn (*magic numbers*) trong mã nguồn, toàn bộ ngưỡng và hằng số vật lý của Module C được đóng gói trong cấu trúc định kiểu có đơn vị tường minh giữa Python (`research/`) và C++17 (`native-core/`):

| Tham số | Giá trị khởi điểm | Đơn vị | Miền tinh chỉnh & Ý nghĩa |
| :--- | :---: | :---: | :--- |
| `window_size` ($W$) | `10` | khung khóa | $W \in \{5, 8, 10, 15\}$ ($\dim(\delta\mathcal{X}) = 15W + 4 = 154$). |
| `sigma_tau_0_s` ($\sigma_{\tau,0}$) | `1.0e-5` (`10 µs`) | $\text{s}$ | Độ lệch chuẩn TOA nền ở SNR cao ($\approx 1{,}7\text{ mm}$). |
| `psr_min`, `kappa_psr` | `5.0`, `10.0` | z-score, không thứ nguyên | Khớp `min_wall_psr = 5.0` của `compute_psr()` (median/MAD); hiệu chỉnh ở Chặng 1/3. |
| `temp_default_c`, `sigma_temp_c` | `25.0`, `4.0` | $^\circ\text{C}$ | Dùng khi máy không có `TYPE_AMBIENT_TEMPERATURE` ($c_0 = 346{,}45\text{ m/s}$). |
| `sigma_px`, `lambda_0`, `lambda_th` | `1.0`, `25000.0`, `2500.0` | $\text{px}$, grad² (`[0,255]`, $15\times 15$) | Quy đổi về chuẩn hóa qua $(f_x', f_y')$; khớp `ADR-002 §2` và `docs/module_b_implementation_spec.md`. |
| `huber_delta` ($\delta_H$), `cauchy_delta` ($\delta_C$) | `1.345`, `2.385` | chuẩn hóa $\sigma$ | Ngưỡng IRLS 95% hiệu quả Gaussian cho Huber (thị giác) và Cauchy (âm thanh). |
| `gating_chi2_threshold` ($\gamma_{\chi^2}$) | `9.21` | $\chi^2_1$ | Cổng Mahalanobis 99% (1 bậc tự do); `10.83` cho 99,9%. |
| `v_sign_deadzone_mps`, `v_doppler_gate_mps` | `0.05`, `0.25` | $\text{m/s}$ | Vùng chết kiểm tra dấu $\Delta\hat{\tau}$ khi đứng yên; cổng đối chiếu Doppler. |
| `sigma_dt_prior_s` ($\sigma_{\delta t,0}$) | `0.050` | $\text{s}$ | Prior yếu cho $\delta t \in [-50, +50]\text{ ms}$ khi thiếu chuyển động kích thích. |
| `lm_max_iters`, `lm_damp_floor` ($\epsilon_{\text{damp}}$) | `5`, `1.0e-6` | lần, — | Giới hạn vòng lặp LM và sàn damping chống suy biến Hessian. |
| `fej_svd_eps` ($\varepsilon_{\text{svd}}$) | `1.0e-8` | — | Ngưỡng triệt trị riêng không gian nhân trong phép phân rã $\mathbf{\Lambda}_p$. |
| `reset_inlier_ratio`, `reset_chi2_dof`, `reset_n_fail` | `0.40`, `5.0`, `3` | —, —, khung/xung | Ngưỡng kích hoạt Partial Reset (3 khung khóa cho thị giác/$\chi^2$; 3 xung Sonar). |
| `z_min_m`, `ray_normal_eps` ($\epsilon_n$) | `0.15`, `1.0e-3` | $\text{m}$, — | Cheirality guard tránh chia 0 / chiếu sau tâm quang học ở Mục 3.2 & 6.2. |

### 9.2. Lộ trình hai chặng (Python Offline đến C++17 NDK)

Quá trình phát triển và kiểm chứng Module C tuân thủ quy trình hai chặng nối tiếp nhau như đã áp dụng thành công ở Module A (PR #2) và Module B (PR #4), kết hợp hệ thống đối chứng đa tầng để đảm bảo tính tái lập:

Ở **Chặng 1 (Python `research/`)**, toàn bộ lõi SWF, các khối Jacobian giải tích, cơ chế Schur Marginalization (FEJ), Partial Reset và Adaptive ESKF được hiện thực hóa bằng NumPy/SciPy (kiểm định `mypy --strict` và `ruff`). Mọi mô phỏng ngẫu nhiên bắt buộc nhận `seed: int` tường minh qua `numpy.random.default_rng(seed)` và lưu siêu dữ liệu `git_sha`, `seed`, bản tuần tự hóa cấu hình cùng phiên bản Python/NumPy/SciPy. Sau khi vượt qua bài kiểm tra sai phân hữu hạn trung tâm cho toàn bộ Jacobian (sai số $< 10^{-6}$), bảo toàn bất biến đa tạp ($\mathbf{R}^\top\mathbf{R} \approx \mathbf{I}$, $\|\mathbf{n}\|_2 \approx 1$, tính đối xứng PSD của hiệp phương sai, bảo toàn không gian nhân 4 chiều sau Schur FEJ) và cả hai kịch bản suy biến cực đoan (tường trắng trơn $\lambda_{\min} = 0$ và Sonar clipping/hút âm `is_unclipped = 0`), bộ giải được chạy Monte-Carlo tối thiểu 100 lượt trên mỗi mức SNR (`-5 dB` đến `+25 dB`) trong phòng hộp 3D mô phỏng nguồn ảnh bậc 1 và bậc 2 để đối chiếu đường cong RMSE với CRLB/ZZB và kiểm tra chỉ số nhất quán NEES trong khoảng tin cậy 95% $\chi^2$. Sau đó, thuật toán được tinh chỉnh trên dữ liệu log thật đồng bộ từ Module D, A và B, đồng thời xuất bộ **Golden Vectors** (nhỏ gọn, gắn phiên bản schema và `rtol`/`atol`) tại `research/golden_vectors/` gồm: (1) phép toán đa tạp $\mathrm{SO}(3)/\mathbb{S}^2$ & vận chuyển song song $\mathbf{B}_{\mathbf{n}}$; (2) toàn bộ khối Jacobian âm thanh/thị giác/IMU; (3) một chu kỳ LM + biên hóa Schur FEJ; (4) Partial Reset; và (5) một chu kỳ dự đoán + cập nhật Stochastic-Cloning Adaptive ESKF.

Ở **Chặng 2 (Pure C++17 `native-core/` và Android NDK)**, toàn bộ thuật toán được chuyển sang C++17 thuần túy sử dụng **Eigen 5.0.1** theo các ràng buộc cứng: dùng độ chính xác **`double` (IEEE-754 float64)** cho toàn bộ $SO(3)$ IMU, SWF LM, Schur FEJ, Homography SVD và ESKF; **cấm tuyệt đối `-ffast-math`**; **cấm phụ thuộc OpenCV hay header Android/JNI/Oboe trong `native-core/`**; **zero heap allocation** trong vòng lặp giải sau `Init()`; và bắt buộc kiểm tra **`std::isfinite()`** tại mọi biên nhập cảm biến và bước cập nhật trạng thái. Khối backend này phải vượt qua `clang-format`, `clang-tidy`, bộ test GoogleTest dưới ASan + UBSan và kiểm chứng tương đương số với toàn bộ Golden Vectors từ Chặng 1 trước khi nối vào luồng `SWF Backend (10–20 Hz)` trên Android NDK ở Giai đoạn 4.

### 9.3. Ngân sách tính toán thời gian thực trên CPU ARM Android

Toàn bộ hệ thống ba luồng được thiết kế để chạy mượt trên một nhân ARM Cortex-A7x mà không cần GPU hay NPU, giữ tổng tải tính toán dưới `15 ms` để luồng SWF vận hành ổn định ở `10–20 Hz` và đầu ra giao diện (qua lan truyền tiến IMU giữa các khung khóa) đạt `20–30 Hz`.

| Khối xử lý | Tham số vận hành (đã đồng bộ Module A/D) | Độ phức tạp | Thời gian ước tính (1 nhân Cortex-A7x, C++ NEON) |
| :--- | :--- | :--- | :--- |
| **Audio DSP (Module A)** | `PFFFT`, $N_{\text{fft}} = 8192$ hoặc $16384$, $f_s = 48\text{ kHz}$, `6,25 Hz` ($T_{\text{PRI}} = 160\text{ ms}$) | $O(N_{\text{fft}} \log N_{\text{fft}})$ | $\approx 0{,}4\text{–}1{,}0\text{ ms/chu kỳ}$ |
| **IC-KLT + Structure Tensor (Module B)** | Ảnh `640×480`, kim tự tháp 3 tầng, $K = 100$, cửa sổ `15×15` | $O(K \cdot |\Omega|)$ | $\approx 2{,}5\text{–}5{,}0\text{ ms/frame}$ |
| **IMU Preintegration (Module B)** | `200–400 Hz` (`250 Hz` trên `realme RMX3461`) | $O(1)$ mỗi mẫu | $< 0{,}2\text{ ms/khung khóa}$ |
| **SWF Backend (Module C)** | $W = 10$ khung khóa ($\dim(\delta\mathcal{X}) = 154$), `3–5` vòng lặp LM (`Eigen::LDLT` `double` cấp phát tĩnh) | $O((15W+4)^3)$ dense / $O(W \cdot 15^3)$ dải hẹp | $\approx 3{,}0\text{–}8{,}0\text{ ms/khung khóa}$ |

### 9.4. Ma trận kiểm chứng, Hệ đối chứng (Baselines) và Bộ chỉ số nghiệm thu

Việc nghiệm thu cuối cùng cho Module C và toàn hệ thống hợp nhất được thực hiện trên ma trận kịch bản đa biến: bốn nhóm vật liệu bề mặt (tường sơn nước trắng trơn, kính/gạch men bóng, tường gỗ/gạch thô, rèm vải/xốp tiêu âm), cự ly $d_\perp \in \{0{,}4; 0{,}8; 1{,}2; 1{,}8; 2{,}5; 3{,}2; 4{,}0\}\text{ m}$, góc tới $\theta \in \{0^\circ, 15^\circ, 30^\circ, 45^\circ\}$ kèm vật cản lệch ngang tạo đa đường và kịch bản xoay đổi sang bức tường thứ hai kiểm tra Partial Reset, năm mức ồn âm học (`35 dBA` đến `75–80 dBA` và âm xung va chạm), trên tối thiểu ba dòng máy Android khác phân khúc. Kết quả của SWF đầy đủ được đối chiếu với năm hệ thống đối chứng gồm **(B1)** Active Sonar thuần, **(B2)** Monocular VIO thuần, **(B3)** Hợp nhất ngưỡng cứng `if/else`, **(B4)** Adaptive ESKF nội bộ (Stochastic Cloning), và **(B5)** ARCore Depth API, cùng sáu thí nghiệm cắt bỏ thành phần (**Ablation A1–A6**: lần lượt tắt bù Doppler Up–Down, Motion-Guided gating, hàm Cauchy, ước lượng trực tuyến $\delta t$, quy tắc FEJ khi biên hóa, và khôi phục thưa Complex OMP).

Bộ chỉ số đánh giá định lượng bắt buộc báo cáo để nghiệm thu Module C gồm ba nhóm: độ chính xác hình học ($\mathrm{RMSE}_d$, $\mathrm{MAE}_d$, sai số phân vị thứ 95 $\mathrm{P95}_d$, sai số góc pháp tuyến tính bằng độ và tỷ lệ mẫu ngoại lai vượt `5 cm` hoặc `5%`), hiệu quả thống kê và tính nhất quán (tỷ số $\mathrm{RMSE}_d / \sqrt{\mathrm{CRLB}_d}$ và đối chiếu ZZB với $\beta_{\text{rms}}$ thực của xung cửa sổ, sai số bình phương chuẩn hóa trung bình NEES trên các đại lượng bất biến gauge trong khoảng tin cậy 95% $\chi^2$, tỷ lệ suy biến khi tường trắng trơn hoặc ồn lớn), và hiệu năng thời gian thực trên thiết bị thật (độ trễ từng khối, độ trễ đầu–cuối tính bằng ms, tần số cập nhật Hz, phần trăm CPU và dung lượng RAM). Đồng thời, hệ thống xác lập rõ bốn điều kiện biên suy biến vật lý không khả thi để tránh ngoại suy sai lệch: bề mặt vừa trắng trơn tuyệt đối vừa hút âm hoàn toàn, nguồn âm cường độ cực đại gây bão hòa ADC kéo dài (`is_unclipped = 0`, tức $I_{\text{clip}} = 1$) kèm mất vân ảnh, góc tới vượt ngưỡng phản xạ gương ($\theta > 50^\circ\text{–}60^\circ$), và phần cứng thiết bị cắt đáp tuyến trên `16 kHz` mà không hỗ trợ `UNPROCESSED`.
