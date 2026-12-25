# Đặc tả Kỹ thuật Triển khai Module B — Optical Flow và Tích phân trước IMU (VIO Frontend)

Tài liệu này xác lập đặc tả kỹ thuật đầy đủ cho việc thiết kế, kiểm chứng và đóng gói **Module B (Optical Flow & On-Manifold IMU Preintegration)** trong hệ thống đo khoảng cách bề mặt đa cảm biến Dista trên thiết bị Android. Kế thừa luồng khung hình Camera2 và dữ liệu quán tính tốc độ cao đã được đồng bộ trên miền thời gian phần cứng **`CLOCK_BOOTTIME`** từ Module D, Module B đảm nhiệm vai trò bám đặc trưng 2D tốc độ cao, khử quay bằng con quay hồi chuyển, tích phân trước IMU trên đa tạp $\mathrm{SO}(3)$, khởi tạo trạng thái ban đầu và trích xuất tín hiệu dẫn đường chuyển động cho tầng hợp nhất phi tuyến ở Module C (SWF Backend).

Tài liệu tuân thủ nghiêm ngặt khung toán học tại [dista_proposal.md](./spec/dista_proposal.md), kiến trúc monorepo và đồng bộ đồng hồ tại [ADR-001](./adr/ADR-001-architecture-and-clock-sync.md), và các quy ước dấu mặt phẳng / đơn vị hiệp phương sai / hình học Android Camera–IMU tại [ADR-002](./adr/ADR-002-plane-normal-and-vio-conventions.md).

Trong kiến trúc bốn khối của hệ thống, Module B giải quyết hai điểm yếu chí mạng của kênh sóng âm đơn lẻ ở Module A:
1. Khi bề mặt tường hút âm mạnh (rèm vải, xốp tiêu âm) hoặc môi trường ồn lớn gây bão hòa ADC (`is_unclipped = 0`), kênh thị giác – quán tính duy trì tính xác định dương của bài toán ước lượng để phép đo không bị đứt quãng.
2. Khi micro đẳng hướng nhận nhiều đỉnh phản xạ đa đường cùng lúc (tường mục tiêu, mặt bàn, trần nhà, tường bên), độ giãn nở quang lưu tịnh tiến sau khi khử quay bằng con quay hồi chuyển ($\alpha_z = v_{C,z}/Z = -\dot{Z}/Z$) xác nhận chiều tiến/lùi của thiết bị so với bề mặt phía trước, đồng nhất dấu với vận tốc hướng tâm $v_r$ của Module A để dẫn đường cho Module C loại bỏ đỉnh đa đường ký sinh.

---

## 1. Phạm vi Chức năng và Hợp đồng Dữ liệu Liên Module

Toàn bộ các phép tính lõi của Module B được triển khai tách biệt hoàn toàn khỏi API Android trong thư viện C++17 thuần túy `native-core/` (không `#include <android/...>`, `<jni.h>`, `<oboe/...>`, không phụ thuộc OpenCV; dùng Eigen `5.0.1` đã khóa trong `harness/profile.json`), dùng chung giữa kiểm thử host Linux (`ASan/UBSan` + Golden Vector với Python `research/`) và thực thi thời gian thực trên `arm64-v8a`.

### 1.1. Bảng Hợp đồng Dữ liệu Liên Module

| Thành phần giao tiếp | Hướng & Nguồn / Đích | Định dạng & Thông số kỹ thuật | Yêu cầu đồng bộ & Chất lượng |
| :--- | :--- | :--- | :--- |
| **Luồng khung hình độ sáng** | Đầu vào từ Module D (`Camera2 API`: `camera_luma.bin`, `camera_frames.csv`) | Ảnh kênh Y (`YUV_420_888`, `uint8`), độ phân giải $640 \times 480$, nhịp $28{,}7\text{–}29{,}8\text{ Hz}$ (mục tiêu $30\text{ fps}$). | Tắt EIS, OIS và lọc nhiễu phần mềm (`NOISE_REDUCTION_MODE_OFF`) khi hỗ trợ; dấu thời gian chuẩn hóa về **`CLOCK_BOOTTIME`** (ns) đơn điệu tăng theo `ADR-001 §4`. |
| **Siêu dữ liệu nội tại & hình học camera** | Đầu vào từ Module D (`session_meta.json` / `CameraCharacteristics`) | `LENS_INTRINSIC_CALIBRATION`, `LENS_DISTORTION`, `SENSOR_INFO_PRE_CORRECTION_ACTIVE_ARRAY_SIZE`, `SCALER_CROP_REGION`, `SENSOR_ORIENTATION`, `SENSOR_INFO_TIMESTAMP_SOURCE`. | Quy đổi bắt buộc từ mảng cảm biến gốc sang khung `640×480` ($\mathbf{K}_{\text{sensor}} \to \mathbf{K}_{\text{stream}}$) theo `ADR-002 §4`; hỗ trợ cấu hình thiết bị dự phòng cho log `schema_version: 1`. |
| **Luồng mẫu IMU tốc độ cao** | Đầu vào từ Module D (`SensorManager` / `imu.csv`) | Gia tốc kế $\tilde{\mathbf{a}}_t$ ($\text{m/s}^2$) và con quay $\tilde{\boldsymbol{\omega}}_t$ ($\text{rad/s}$), tần số $200\text{–}400\text{ Hz}$ ($250\text{ Hz}$ trên `realme RMX3461`). | Hai luồng sự kiện **bất đồng bộ** (`t_acc != t_gyro`) cùng miền **`CLOCK_BOOTTIME`** (ns); phải ghép/nội suy tuyến tính và cắt biên chính xác tại mốc khung hình $t_i, t_j$. |
| **Đỉnh Sonar khởi tạo (tùy chọn)** | Đầu vào từ Module A (hoặc qua Module C) | Đỉnh hợp lệ đầu tiên $(\hat{\tau}_{\text{echo},0}, \mathrm{PSR}_0)$ kèm $c(T)$ và cờ `is_unclipped = 1`. | Dùng ấn định tỷ lệ mét $d_0$ khi khởi tạo $\mathcal{X}^{(0)}$. Nếu chưa có Sonar, Module B xuất trạng thái khởi tạo không tỷ lệ (*scale-free*) để Module C neo $d_0$ sau. |
| **Phản hồi trạng thái & bias** | Đầu vào phản hồi từ Module C (`SWF Backend`) | Thiên lệch cập nhật $(\hat{\mathbf{b}}_g, \hat{\mathbf{b}}_a)$ và ước lượng hiện tại $(\hat{\mathbf{T}}_i, \hat{\mathbf{T}}_j, \hat{\pi})$ của cửa sổ trượt. | Dùng $(\hat{\mathbf{b}}_g, \hat{\mathbf{b}}_a)$ làm điểm tuyến tính hóa tích phân trước và khử quay; dùng $\hat{\pi} = (\hat{\mathbf{n}}, \hat{d})$ để tính $\rho_{\text{inlier}}$ phát hiện đổi mặt phẳng. |
| **Nhân tử quán tính tích phân trước** | Đầu ra đẩy sang Module C (`SWF Backend`) | $(\Delta\tilde{\mathbf{R}}_{ij}, \Delta\tilde{\mathbf{v}}_{ij}, \Delta\tilde{\mathbf{p}}_{ij})$, $\Delta t_{ij}$, $\boldsymbol{\Sigma}_{\text{imu}, ij} \in \mathbb{R}^{15\times 15}$, điểm tuyến tính hóa $(\bar{\mathbf{b}}_{g,i}, \bar{\mathbf{b}}_{a,i})$ và 5 Jacobian hiệu chỉnh bias bậc 1. | Tạo một ràng buộc tương đối duy nhất trên $\mathrm{SO}(3)$ giữa hai khung khóa liên tiếp $(i, j)$ mà không phải tích phân lại khi SWF cập nhật tư thế hoặc bias nhỏ. |
| **Nhân tử thị giác & Trọng số kết cấu** | Đầu ra đẩy sang Module C (`SWF Backend`) | Tập điểm bám đã khử méo trên mặt phẳng ảnh chuẩn hóa $\{(\text{track\_id}, \bar{\mathbf{u}}_i^l, \bar{\mathbf{u}}_j^l, \lambda_{\min}(\mathbf{M}_l), \boldsymbol{\Sigma}_{\text{vis}, l})\}$. | $\boldsymbol{\Sigma}_{\text{vis}, l}$ co giãn theo $\lambda_{\min}(\mathbf{M}_l)$ và quy đổi đúng thứ nguyên tọa độ chuẩn hóa (`ADR-002 §2`); loại bỏ ngay điểm có $\lambda_{\min}(\mathbf{M}_l) < \lambda_{\text{th}}$. |
| **Tín hiệu dẫn đường & Khởi tạo** | Đầu ra đẩy sang Module C (`SWF Backend`) | `expansion_rate_s_inv` ($\alpha_z = -\dot{Z}/Z$), `z_dot_over_z_s_inv` ($\dot{Z}/Z$), tỷ lệ inlier mô hình $\rho_{\text{inlier}}$, cờ `plane_switch_detected`, điểm mồi $\mathcal{X}^{(0)}$. | $\alpha_z > 0$ khi tiến gần tường (cùng dấu với $v_r > 0$ ở Module A); phát cờ đứt gãy hình học khi $\rho_{\text{inlier}} < 0{,}4$ liên tiếp $N_{\text{fail}} = 3$ khung khóa đủ vân. |

### 1.2. Ranh giới Sở hữu Hàm Phần dư và Ma trận Jacobian (Proposal §1.7)

Để tránh lặp mã giữa Module B và Module C đồng thời đáp ứng cổng kiểm định toán học bắt buộc tại `.agents/rules/10-python-research.md`:
* **Module B sở hữu và kiểm định sai phân hữu hạn ($< 10^{-6}$):**
  1. 5 ma trận Jacobian hiệu chỉnh bias tích phân trước IMU ($\mathbf{J}_{\Delta\mathbf{R}}^{\mathbf{b}_g}, \mathbf{J}_{\Delta\mathbf{v}}^{\mathbf{b}_g}, \mathbf{J}_{\Delta\mathbf{v}}^{\mathbf{b}_a}, \mathbf{J}_{\Delta\mathbf{p}}^{\mathbf{b}_g}, \mathbf{J}_{\Delta\mathbf{p}}^{\mathbf{b}_a}$).
  2. Hàm đánh giá phần dư và các khối Jacobian trạng thái giải tích theo nhiễu loạn phải ($\boxplus$) cho **nhân tử thị giác** $(\mathbf{r}_{\text{vis}, ij}^l, \frac{\partial \mathbf{r}_{\text{vis}}}{\partial \delta\mathcal{X}})$ và **nhân tử quán tính** $(\mathbf{r}_{\text{imu}, ij}, \frac{\partial \mathbf{r}_{\text{imu}}}{\partial \delta\mathcal{X}})$ đúng theo Proposal §1.7.
* **Module C (SWF Backend)** trực tiếp gọi lại hai khối nhân tử này (cùng nhân tử âm thanh từ Module A) để lắp ghép hệ phương trình chuẩn thưa Levenberg–Marquardt, hàm mất mát bền vững Huber/Cauchy và phép biên hóa Schur FEJ.

---

## 2. Thu nhận, Hiệu chuẩn Cảm biến, Đồng hồ và Hệ quy chiếu

Ba hệ tọa độ trực chuẩn thuận tay phải được định nghĩa thống nhất với Đề cương §1.1 và `ADR-002`:
* **Hệ thế giới $\{W\}$:** trục $+z_W$ hướng ngược vector trọng trường, $\mathbf{g}^W = [0, 0, -g]^\top$ với $g = 9{,}80665\text{ m/s}^2$.
* **Hệ thân / IMU $\{B\}$:** hệ tọa độ cảm biến gốc Android ($+X_B$ sang phải màn hình, $+Y_B$ hướng lên tai nghe, $+Z_B$ hướng vuông góc ra ngoài mặt màn hình trước).
* **Hệ camera $\{C\}$:** trục $+X_C$ dọc theo chiều tăng chỉ số cột $u$, $+Y_C$ dọc theo chiều tăng chỉ số hàng $v$ của ảnh thô `640×480`, trục quang học $+Z_C$ hướng ra ngoài ống kính sau, liên kết cứng với $\{B\}$ bởi $(\mathbf{R}_{BC}, \mathbf{p}_{BC})$.
* **Mặt phẳng tường mục tiêu $\pi = (\mathbf{n}, d)$ (`ADR-002 §1`):** tham số hóa Hesse $\mathbf{n}^\top \mathbf{P}_W = d$ với $\|\mathbf{n}\|_2 = 1$ hướng **từ trong không gian phòng đâm vào bề mặt tường** (do đó với camera nhìn về phía tường ta luôn có $\mathbf{n}_{C_i}^\top \mathbf{e}_3 > 0$ và khoảng cách vuông góc $d_{\perp, i} = d_{C_i} = d - \mathbf{n}^\top \mathbf{p}_{C_i} > 0$).

Trước khi chạy thuật toán thị giác – quán tính, tầng tiền xử lý cảm biến phải thực thi bốn quy tắc bắt buộc:

1. **Chuẩn hóa miền thời gian cứng về `CLOCK_BOOTTIME` (`ADR-001 §4`):**
   * Toàn bộ dấu thời gian mẫu IMU và khung hình Camera2 được biểu diễn theo nanosecond trên **`CLOCK_BOOTTIME`**.
   * Kiểm tra `camera.timestamp_source`: nếu `"REALTIME"` (như trên `realme RMX3461`), giữ nguyên `t_cam_boot_ns = t_cam_raw_ns`; nếu `"UNKNOWN"`, bắt buộc cộng độ lệch đo tại đầu phiên `t_cam_boot_ns = t_cam_raw_ns + clock_offset_boottime_minus_monotonic_ns` (từ `ClockSyncAnchor` trong `session_meta.json`). Phần trễ dư giữa camera và âm thanh được biến trạng thái $\delta t$ ở Module C hấp thụ trực tuyến.
   * Từ chối hoặc gắn cờ mọi khung hình/mẫu không đơn điệu tăng.

2. **Quy đổi nội tại Camera2 từ mảng cảm biến sang khung `640×480` (`ADR-002 §4`):**
   * Trên Android Camera2, khóa `LENS_INTRINSIC_CALIBRATION = [f_x, f_y, c_x, c_y, s]` luôn nằm trong hệ tọa độ của `SENSOR_INFO_PRE_CORRECTION_ACTIVE_ARRAY_SIZE` $(W_{\text{pre}}, H_{\text{pre}})$ — **không phải** độ phân giải đầu ra `640×480`. Ví dụ trên `realme RMX3461`, `[2943.75, 2943.75, 2000.0, 1500.0, 0.0]` ứng với mảng $4000 \times 3000$.
   * Xác định vùng cắt hiệu dụng $(x_{\text{crop}}, y_{\text{crop}}, W_{\text{crop}}, H_{\text{crop}})$ từ `SCALER_CROP_REGION` (mặc định bằng `SENSOR_INFO_ACTIVE_ARRAY_SIZE`, cắt giữa theo tỷ lệ khung $640/480 = 4{:}3$ nếu tỷ lệ cảm biến khác $4{:}3$), sau đó quy đổi về ma trận $\mathbf{K}_{\text{stream}}$:
     $$s_x = \frac{W_{\text{out}}}{W_{\text{crop}}}, \quad s_y = \frac{H_{\text{out}}}{H_{\text{crop}}}, \quad f_x' = f_x s_x, \quad f_y' = f_y s_y, \quad c_x' = (c_x - x_{\text{crop}})s_x, \quad c_y' = (c_y - y_{\text{crop}})s_y, \quad s' = s \cdot s_x$$
     *(Kiểm chứng trên `realme RMX3461`: $s_x = s_y = 640/4000 = 0{,}16 \implies f_x' = f_y' = 471{,}0\text{ px},\; c_x' = 320{,}0\text{ px},\; c_y' = 240{,}0\text{ px}$.)*
   * Nếu thiết bị không cung cấp `LENS_INTRINSIC_CALIBRATION`, suy diễn trên mảng cảm biến từ `LENS_INFO_AVAILABLE_FOCAL_LENGTHS` ($f_{\text{mm}}$) và `SENSOR_INFO_PHYSICAL_SIZE` ($W_{\text{mm}}, H_{\text{mm}}$): $f_x = f_{\text{mm}} W_{\text{pre}} / W_{\text{mm}}$, $f_y = f_{\text{mm}} H_{\text{pre}} / H_{\text{mm}}$, $c_x = W_{\text{pre}}/2$, $c_y = H_{\text{pre}}/2$, rồi áp dụng cùng công thức co giãn ở trên.
   * **Lưu ý nâng cấp Logger Module D:** `Camera2Logger.kt` (`schema_version: 1`) hiện mới ghi `lens_intrinsic_calibration` và `lens_distortion`. Cần mở rộng lên `schema_version: 2` (tương thích ngược) để ghi thêm `pre_correction_active_array_size`, `active_array_size`, `physical_size_mm`, `focal_lengths_mm`, `scaler_crop_region`, `sensor_orientation_deg`, và `distortion_correction_mode`. Với các log `v1` hiện có của `realme RMX3461`, trình nạp offline dùng cấu hình thiết bị mặc định (`4000×3000`, `sensor_orientation_deg = 90`).
   * Tắt chống rung điện tử EIS, chống rung quang học OIS và lọc nhiễu phần mềm (`NOISE_REDUCTION_MODE_OFF`) khi phần cứng hỗ trợ. Do lấy nét tự động (AF) và phơi sáng tự động (AE) có thể gây thay đổi tiêu cự nhỏ (*focus breathing*) hoặc nhảy độ sáng toàn khung, kênh IC-KLT bắt buộc chuẩn hóa trừ trung bình cục bộ trên cửa sổ ảnh mẫu (§3.1).

3. **Khử méo ống kính (`LENS_DISTORTION`) và Ngoại tham số Camera–IMU $(\mathbf{R}_{BC}, \mathbf{p}_{BC})$:**
   * Sau khi đưa tọa độ pixel bám được $(u_d, v_d)$ sang tọa độ chuẩn hóa méo $[x_d, y_d, 1]^\top = \mathbf{K}_{\text{stream}}^{-1}[u_d, v_d, 1]^\top$, thực hiện khử méo Brown–Conrady chuẩn Android API 28+ (`LENS_DISTORTION` $= [\kappa_1, \kappa_2, \kappa_3, \kappa_4, \kappa_5]$) bằng cách nghịch đảo ánh xạ thuận:
     $$x_d = x_u(1 + \kappa_1 r^2 + \kappa_2 r^4 + \kappa_3 r^6) + 2\kappa_4 x_u y_u + \kappa_5(r^2 + 2x_u^2)$$
     $$y_d = y_u(1 + \kappa_1 r^2 + \kappa_2 r^4 + \kappa_3 r^6) + \kappa_4(r^2 + 2y_u^2) + 2\kappa_5 x_u y_u, \qquad r^2 = x_u^2 + y_u^2$$
     bằng tối đa `10` vòng Gauss–Newton (ngưỡng hội tụ $10^{-9}\text{ rad}$), có nhánh đi tắt đồng nhất (*identity fast-path*) khi $\|\boldsymbol{\kappa}\|_\infty = 0$ hoặc khi HAL đã bật `DISTORTION_CORRECTION_MODE != OFF`.
   * Với ngoại tham số cứng $(\mathbf{R}_{BC}, \mathbf{p}_{BC})$, ưu tiên đọc bộ tham số đã hiệu chuẩn bằng **Kalibr** (hoặc `LENS_POSE_ROTATION`/`LENS_POSE_TRANSLATION` nếu nhà sản xuất hiệu chuẩn chuẩn xác). Khi chưa hiệu chuẩn Kalibr, sử dụng ma trận xoay danh định theo `SENSOR_ORIENTATION` $\theta_s \in \{0^\circ, 90^\circ, 180^\circ, 270^\circ\}$ (`ADR-002 §4`):
     $$\mathbf{R}_{BC}^{\text{nom}}(\theta_s) = \operatorname{diag}(1, -1, -1)\,\mathbf{R}_z(+\theta_s) \quad \xrightarrow{\;\theta_s = 90^\circ\;} \quad \mathbf{R}_{BC}^{\text{nom}}(90^\circ) = \begin{bmatrix} 0 & -1 & 0 \\ -1 & 0 & 0 \\ 0 & 0 & -1 \end{bmatrix}, \qquad \mathbf{p}_{BC}^{\text{nom}} = \mathbf{0}$$

4. **Kiểm soát trôi tích phân kép của gia tốc kế:**
   * Một sai lệch góc nghiêng $\delta\phi = 1^\circ \approx 0{,}0175\text{ rad}$ làm lọt thành phần trọng trường $\delta a = g\sin(\delta\phi) \approx 0{,}171\text{ m/s}^2$, gây sai số vị trí $\Delta p(t) = \frac{1}{2}\delta a\,t^2$ lên tới $2{,}14\text{ m}$ sau $5{,}0\text{ s}$ không neo. Do đó, Module B chỉ tích phân trước tương đối giữa hai khung khóa ngắn ($\Delta t_{ij} \le 0{,}16\text{–}0{,}20\text{ s}$, sai số trôi $< 3{,}4\text{ mm}$) và đẩy việc neo tỷ lệ mét cùng hiệu chuẩn bias cho SWF Backend ở Module C.

---

## 3. Mô hình Kênh Thị giác (IC-KLT, Khử quay Gyro và Hình học Mặt phẳng)

Kênh thị giác trong Module B hoạt động theo kiến trúc **phi điểm 3D (*structureless planar VIO*)**: bám đặc trưng 2D bằng Inverse Compositional KLT và mô hình hóa trực tiếp ràng buộc mặt phẳng tường qua Homography, giữ nguyên kích thước vector trạng thái tối ưu gọn nhẹ.

### 3.1. Phát hiện Đặc trưng, Kim tự tháp Ảnh và Inverse Compositional KLT

Để bảo đảm sai số số học khớp giữa bản Python và C++17 (Golden Vector), hợp đồng xử lý ảnh được khóa cứng như sau:

* **Biểu diễn ảnh & Kim tự tháp 3 tầng:** Đọc trực tiếp kênh Y (`uint8`), chuyển sang `float32` miền giá trị **$[0, 255]$**. Dựng kim tự tháp 3 tầng (`L = 0`: $640\times 480$, `L = 1`: $320\times 240$, `L = 2`: $160\times 120$) bằng phép lọc làm mượt tách biến 5-tap Gaussian $\frac{1}{16}[1, 4, 6, 4, 1]$ theo hàng rồi theo cột (bọc biên kiểu nhân bản *replicate*), tiếp theo là lấy mẫu cách 2 (*2× decimation*, lấy chỉ số chẵn `2r, 2c`).
* **Toán tử đạo hàm & Nội suy:** Gradient ảnh tại điểm nguyên tính bằng sai phân trung tâm $I_x(u,v) = \frac{1}{2}(I(u+1,v) - I(u-1,v))$, $I_y(u,v) = \frac{1}{2}(I(u,v+1) - I(u,v-1))$; truy cập ảnh tại tọa độ cận pixel dùng **nội suy song tuyến tính (bilinear)**.
* **Phát hiện & Phân bố điểm đặc trưng (Shi–Tomasi + Grid Bucketing):**
  * Tính trị riêng nhỏ nhất $\lambda_{\min}(\mathbf{M}_l)$ của Structure Tensor (§3.4) trên ảnh tầng `L = 0` và chỉ giữ các ứng viên thỏa $\lambda_{\min}(\mathbf{M}_l) \ge \lambda_{\text{th}}$ nằm cách mép ảnh tối thiểu `border_margin_px = 32 px` (đảm bảo cửa sổ $15\times 15$ ở tầng thô `L = 2` bán kính `7 px` tương ứng `28 px` ở `L = 0` không vượt biên).
  * Chia ảnh thành lưới **`8 × 6` ô** (`80 × 80 px` mỗi ô), sắp xếp ứng viên giảm dần theo $\lambda_{\min}$ và chọn tham lam với bán kính loại trừ tối thiểu **`min_feature_dist_px = 24 px`** (tối đa `ceil(K / 48) + 1 = 4` điểm/ô, tổng mục tiêu **$K = 100$** điểm) để ngăn toàn bộ đặc trưng dồn cục vào một góc tường (gây suy biến điều kiện số cho Homography và $\alpha_z$).
  * Mỗi đặc trưng được gắn một `track_id` đơn điệu tăng; tự động bổ sung điểm mới (với mặt nạ loại trừ `24 px` quanh các điểm đang sống) khi số track hợp lệ tụt dưới **`K_replenish = 75`** hoặc ngay sau khi tạo khung khóa mới.
* **Bám đặc trưng Inverse Compositional Lucas–Kanade (2-DoF tịnh tiến):**
  * Khóa mô hình biến dạng là **tịnh tiến 2-DoF** $\mathbf{W}(\mathbf{x}; \mathbf{q}) = \mathbf{x} + \mathbf{q}$ với cửa sổ $\Omega$ kích thước **`15 × 15`** (bán kính $r = 7\text{ px}$). Khi đó $\frac{\partial \mathbf{W}}{\partial \mathbf{q}}\big|_{\mathbf{0}} = \mathbf{I}_2$, và ma trận Hessian tiền tính toán một lần cho mỗi tầng chính là Structure Tensor $2 \times 2$: $\mathbf{H}_{\text{LK}} = \sum_{\mathbf{x}\in\Omega}\nabla T(\mathbf{x})\nabla T(\mathbf{x})^\top$.
  * Để miễn nhiễm với cả dịch chuyển độ sáng cộng lẫn thay đổi độ phơi sáng nhân do Auto-Exposure (AE), hàm mục tiêu sử dụng cửa sổ **trừ trung bình và chuẩn hóa độ tương phản (*affine-invariant zero-mean contrast-normalized IC-KLT*)**: với $N = |\Omega| = 225$, tiền tính toán một lần mỗi tầng $\bar{T} = \frac{1}{N}\sum_{k} T_k$, $\tilde{T}_k = T_k - \bar{T}$, $s_T = \sqrt{\frac{1}{N}\sum_k \tilde{T}_k^2}$ (loại track nếu $s_T < 10^{-3}$); giữ nguyên $\mathbf{H}_{\text{LK}} = \sum_k \nabla T_k \nabla T_k^\top$ trên thang $[0, 255]$ để ngưỡng $\lambda_{\min}(\mathbf{H}_{\text{LK}}) \ge \lambda_{\text{th,lvl}}$ và $\boldsymbol{\Sigma}_{\text{vis}, l}$ không đổi. Tại mỗi vòng lặp trên ảnh đích $I(\mathbf{u}_j)$, tính $\bar{I} = \frac{1}{N}\sum_k I_k$, $\tilde{I}_k = I_k - \bar{I}$, $s_I = \sqrt{\frac{1}{N}\sum_k \tilde{I}_k^2}$ (loại track nếu $s_I < 10^{-3}$), hệ số co giãn tương phản $\gamma = s_T / s_I$:
    $$\min_{\Delta\mathbf{q}} \sum_{k \in \Omega} \left[ \tilde{T}_k(\Delta\mathbf{q}) - \gamma \tilde{I}_k(\mathbf{q}) \right]^2, \qquad \Delta\mathbf{q} = \mathbf{H}_{\text{LK}}^{-1}\sum_{k\in\Omega}\nabla T_k\big[\gamma \tilde{I}_k - \tilde{T}_k\big], \qquad \mathbf{q} \leftarrow \mathbf{q} - \Delta\mathbf{q}$$
  * **Điểm mồi dự đoán bằng con quay hồi chuyển:** Tại tầng thô nhất `L = 2`, dự đoán vị trí ban đầu của mỗi điểm từ xoay tích phân trước $\Delta\tilde{\mathbf{R}}_{C_j C_i} = \mathbf{R}_{BC}^\top \Delta\tilde{\mathbf{R}}_{ij}^\top \mathbf{R}_{BC}$ qua phép chiếu $\mathbf{u}_j^{(0)} = \mathbf{K}_{\text{stream}}\,\pi_{\text{proj}}(\Delta\tilde{\mathbf{R}}_{C_j C_i}\bar{\mathbf{u}}_i)$ để mở rộng miền hội tụ khi người dùng xoay cổ tay nhanh.
  * **Tiêu chí hội tụ & Lọc điểm lỗi:** Tối đa `max_iters_per_level = 10` vòng/tầng, dừng sớm khi $\|\Delta\mathbf{q}\|_2 < 10^{-2}\text{ px}$; loại điểm nếu $\lambda_{\min}(\mathbf{H}_{\text{LK}}) < \lambda_{\text{th,lvl}}$, điểm ra ngoài vùng biên an toàn, hoặc không đạt kiểm tra nhất quán xuôi–ngược (**Forward–Backward check**: bám ngược $I_j \to I_i$ và loại nếu $\|\mathbf{u}_i - \mathbf{u}_i^{\text{back}}\|_2 > \tau_{\text{fb}} = 1{,}0\text{ px}$).

### 3.2. Trường Vận tốc Ảnh 3D, Khử quay Gyroscope và Ước lượng Độ giãn nở ($\alpha_z$)

Với tọa độ chuẩn hóa đã khử méo $\bar{\mathbf{u}} = [x, y, 1]^\top$ có độ sâu $Z > 0$ trong hệ $\{C\}$, trường vận tốc quang lưu tuân theo phương trình Longuet–Higgins và Prazdny (1980):

$$\begin{bmatrix} \dot{x} \\ \dot{y} \end{bmatrix} = \frac{1}{Z} \begin{bmatrix} -1 & 0 & x \\ 0 & -1 & y \end{bmatrix} \mathbf{v}_C + \begin{bmatrix} xy & -(1+x^2) & y \\ 1+y^2 & -xy & -x \end{bmatrix} \boldsymbol{\omega}_C$$

Trong triển khai rời rạc giữa hai khung ảnh liên tiếp $(t_i, t_j)$ (khoảng $33\text{ ms}$, chứa ~8 mẫu IMU ở $250\text{ Hz}$), thay vì chỉ lấy một mẫu vận tốc góc tức thời $\tilde{\boldsymbol{\omega}}$ (dễ sai lệch khi xoay nhanh), Module B **khử quay chính xác bằng phép xoay hữu hạn** từ tích phân trước IMU $\Delta\tilde{\mathbf{R}}_{C_j C_i} = \mathbf{R}_{BC}^\top \Delta\tilde{\mathbf{R}}_{ij}^\top \mathbf{R}_{BC}$:

$$\mathbf{u}_i^{\text{rot}, l} = \pi_{\text{proj}}\!\left(\Delta\tilde{\mathbf{R}}_{C_j C_i}\,\bar{\mathbf{u}}_i^l\right), \qquad \dot{\mathbf{u}}_{\text{trans}}^l = \begin{bmatrix} \dot{x}_{\text{trans}}^l \\ \dot{y}_{\text{trans}}^l \end{bmatrix} = \frac{\mathbf{u}_j^l - \mathbf{u}_i^{\text{rot}, l}}{\Delta t_{ij}}$$

*(Trong trường hợp kiểm thử tức thời với tốc độ góc nhỏ, biểu thức trên hội tụ về phép trừ trực tiếp $\mathbf{B}_{\text{rot}}(x, y)\boldsymbol{\omega}_C$ với $\boldsymbol{\omega}_C = \mathbf{R}_{BC}^\top(\tilde{\boldsymbol{\omega}} - \mathbf{b}_g)$.)*

Để tách thành phần tiến/lùi khỏi chuyển động dịch ngang $(v_{C,x}, v_{C,y})$ mà không bị kỳ dị quanh tâm ảnh $(x, y) \approx (0, 0)$, Module B giải bài toán bình phương tối thiểu bền vững **3 ẩn** (Huber-IRLS, 5 vòng, ngưỡng $\delta_{\text{flow}} = 0{,}02\text{ rad/s}$) trên tập $K_{\text{valid}} \ge 6$ điểm bám đạt chuẩn:

$$\begin{bmatrix} -1 & 0 & x_i^l \\ 0 & -1 & y_i^l \end{bmatrix} \begin{bmatrix} \alpha_x \\ \alpha_y \\ \alpha_z \end{bmatrix} = \begin{bmatrix} \dot{x}_{\text{trans}}^l \\ \dot{y}_{\text{trans}}^l \end{bmatrix}, \qquad \boldsymbol{\alpha} = \begin{bmatrix} v_{C,x}/Z \\ v_{C,y}/Z \\ v_{C,z}/Z \end{bmatrix}$$

Theo quy ước dấu tại `ADR-002 §3`:
* **`expansion_rate_s_inv`**: $\alpha_z = v_{C,z}/Z = -\dot{Z}/Z$ (dương khi thiết bị **tiến lại gần** tường, âm khi lùi xa — **cùng dấu với vận tốc hướng tâm $v_r > 0$ của Module A**).
* **`z_dot_over_z_s_inv`**: $\dot{Z}/Z = -\alpha_z$ (âm khi tiến lại gần tường).
* **Ghi chú biên độ & hình học:** (i) Nếu cánh tay đòn $\mathbf{p}_{BC} \neq \mathbf{0}$ và cổ tay xoay nhanh, vận tốc tâm camera là $\mathbf{v}_C = \mathbf{R}_{BC}^\top(\mathbf{v}_B + \boldsymbol{\omega}_B \times \mathbf{p}_{BC})$; (ii) trên tường nghiêng lớn ($\theta \approx 30^\circ\text{–}45^\circ$), dịch chuyển ngang lớn có thể tạo một thành phần giãn nở phụ tỷ lệ với $v_{C,x} n_{C,x}/d_C$, nên $\alpha_z$ được dùng như **tín hiệu xác nhận dấu/nhịp chuyển động hỗ trợ** kết hợp với vận tốc 3D của SWF trong cổng lọc đa đường ở Module C, không dùng thay thế ước lượng độ sâu tuyến tính.

### 3.3. Ràng buộc Mặt phẳng Tường qua Ma trận Homography và Phần dư Thị giác

Theo `ADR-002 §1` và Đề cương §1.3, với mọi điểm đặc trưng $l$ nằm trên mặt phẳng tường $\pi = (\mathbf{n}, d)$ ($\mathbf{n}^\top \mathbf{P}_W = d$), phép ánh xạ tọa độ chuẩn hóa từ khung khóa $i$ sang khung khóa $j$ tuân theo ma trận Homography cảm sinh bởi mặt phẳng (dấu **`+`**):

$$\mathbf{H}_{ji}(\mathcal{X}) = \mathbf{R}_{C_j C_i} + \frac{\mathbf{t}_{C_j C_i}\,\mathbf{n}_{C_i}^\top}{d_{C_i}}$$

trong đó:
$$\mathbf{R}_{C_i} = \mathbf{R}_i \mathbf{R}_{BC}, \qquad \mathbf{p}_{C_i} = \mathbf{p}_i + \mathbf{R}_i \mathbf{p}_{BC}, \qquad \mathbf{R}_{C_j C_i} = \mathbf{R}_{C_j}^\top \mathbf{R}_{C_i}, \qquad \mathbf{t}_{C_j C_i} = \mathbf{R}_{C_j}^\top(\mathbf{p}_{C_i} - \mathbf{p}_{C_j})$$
$$\mathbf{n}_{C_i} = \mathbf{R}_{C_i}^\top \mathbf{n}, \qquad d_{C_i} = d - \mathbf{n}^\top \mathbf{p}_{C_i} > 0$$

Phần dư chiếu lại 2 chiều (trên tọa độ chuẩn hóa, không thứ nguyên) của điểm thứ $l$ là:

$$\mathbf{r}_{\text{vis}, ij}^l(\mathcal{X}) = \begin{bmatrix} x_j^l \\ y_j^l \end{bmatrix} - \pi_{\text{proj}}\!\left(\mathbf{H}_{ji}(\mathcal{X})\bar{\mathbf{u}}_i^l\right), \qquad \pi_{\text{proj}}\!\left([a, b, c]^\top\right) = \begin{bmatrix} a/c \\ b/c \end{bmatrix}$$

Biểu diễn giao điểm tia tương đương để tính 6 khối Jacobian giải tích theo nhiễu loạn phải (Đề cương §1.7, kiểm định sai phân hữu hạn $< 10^{-6}$): đặt $\mathbf{v}_i = \mathbf{R}_{C_i}\bar{\mathbf{u}}_i^l$, $Z_i = \frac{d - \mathbf{n}^\top \mathbf{p}_{C_i}}{\mathbf{n}^\top \mathbf{v}_i}$ (bắt buộc $Z_i > 0$ và $c = (\mathbf{P}_{C_j})_z > 0$), $\mathbf{P}_W = \mathbf{p}_{C_i} + Z_i \mathbf{v}_i$, $\mathbf{P}_{C_j} = \mathbf{R}_{C_j}^\top(\mathbf{P}_W - \mathbf{p}_{C_j})$, $\mathbf{P}_{B_i} = \mathbf{p}_{BC} + Z_i \mathbf{R}_{BC}\bar{\mathbf{u}}_i^l$ và $\boldsymbol{\Pi}_i = \mathbf{I}_3 - \frac{\mathbf{v}_i \mathbf{n}^\top}{\mathbf{n}^\top \mathbf{v}_i}$, khi đó $\frac{\partial \mathbf{r}_{\text{vis}}}{\partial \delta\mathcal{X}} = -\mathbf{J}_{\text{proj}}(\mathbf{P}_{C_j})\frac{\partial \mathbf{P}_{C_j}}{\partial \delta\mathcal{X}}$ với đầy đủ các khối đạo hàm theo $(\mathbf{p}_j, \delta\boldsymbol{\phi}_j, \mathbf{p}_i, \delta\boldsymbol{\phi}_i, d, \delta\boldsymbol{\xi}_\pi)$ như Đề cương §1.7.

### 3.4. Trọng số Suy biến Kết cấu Ảnh qua Structure Tensor

Trên mỗi điểm đặc trưng $l$ tại tầng `L = 0` (ảnh `float32` miền $[0, 255]$, cửa sổ $\Omega_l$ kích thước $15\times 15$, $|\Omega_l| = 225$), ma trận Structure Tensor đối xứng $2\times 2$ được tính như sau:

$$\mathbf{M}_l = \sum_{\mathbf{x} \in \Omega_l} \nabla I(\mathbf{x})\nabla I(\mathbf{x})^\top = \begin{bmatrix} M_{xx} & M_{xy} \\ M_{xy} & M_{yy} \end{bmatrix}, \qquad \lambda_{\min}(\mathbf{M}_l) = \frac{1}{2}\!\left(M_{xx} + M_{yy} - \sqrt{(M_{xx} - M_{yy})^2 + 4 M_{xy}^2}\right)$$

Tuân thủ `ADR-002 §2`, hiệp phương sai đo thị giác tương ứng với phần dư chuẩn hóa $\mathbf{r}_{\text{vis}, ij}^l$ phải được quy đổi qua tiêu cự $(f_x', f_y')$ của khung `640×480`:

$$\boldsymbol{\Sigma}_{\text{vis}, l} = \left(1 + \frac{\lambda_0}{\lambda_{\min}(\mathbf{M}_l)}\right)\operatorname{diag}\!\left(\frac{\sigma_{\text{px}}^2}{(f_x')^2},\; \frac{\sigma_{\text{px}}^2}{(f_y')^2}\right)$$

* **Tham số mặc định có đơn vị rõ ràng** (cấu hình trong dataclass/struct, tinh chỉnh thêm trên log tường thật ở Chặng 1): $\sigma_{\text{px}} = 1{,}0\text{ px}$, ngưỡng loại bỏ $\lambda_{\text{th}} = 2\,500$ (tương đương độ dốc RMS tối thiểu $\sim 3{,}3$ mức xám/pixel theo cả hai phương, vượt xa nhiễu cảm biến nền tường trắng trơn), hằng số co giãn $\lambda_0 = 25\,000$ (tương đương độ dốc RMS $\sim 10{,}5$ mức xám/pixel).
* Mọi điểm có $\lambda_{\min}(\mathbf{M}_l) < \lambda_{\text{th}}$ bị loại ngay khỏi tập nhân tử thị giác. Khi toàn bộ khung hình hướng vào tường trắng trơn ($\lambda_{\min}(\mathbf{M}_l) < \lambda_{\text{th}}$ với mọi điểm), ma trận thông tin thị giác $\mathbf{I}_{\text{vis}} = \mathbf{0}$, nhường hoàn toàn quyền dẫn đường cho kênh Sonar + IMU mà không gây bước nhảy gián đoạn.

---

## 4. Mô hình Quán tính (On-Manifold IMU Preintegration trên $\mathrm{SO}(3)$)

Module B nén toàn bộ chuỗi mẫu gia tốc kế và con quay hồi chuyển tốc độ cao ($200\text{–}400\text{ Hz}$) giữa hai khung khóa $i$ và $j$ thành một nhân tử tương đối duy nhất trên đa tạp $\mathrm{SO}(3)$ theo Forster et al. (2016) và Đề cương §1.4. Toàn bộ khối này chạy bằng **`double` (IEEE-754 float64)** trong cả Python lẫn C++17.

### 4.1. Ghép luồng IMU Bất đồng bộ Android và Cắt biên Khung hình

Do `SensorManager` / `ImuLogger.kt` ghi nhận `TYPE_ACCELEROMETER` và `TYPE_GYROSCOPE` như hai luồng sự kiện độc lập (`t_acc != t_gyro`, $\Delta t_m$ không cố định, có thể có mốc trùng nhau $\Delta t_m = 0$ vì bộ lọc đơn điệu dùng `>=`), trước khi tích phân giữa $[t_i, t_j]$ phải thực hiện:
1. **Hợp nhất & nội suy tuyến tính:** Xây dựng chuỗi mẫu đã ghép $\{(t_m, \tilde{\boldsymbol{\omega}}_m, \tilde{\mathbf{a}}_m)\}$ bằng cách lấy tập mốc thời gian của con quay làm trục chính và nội suy tuyến tính gia tốc kế tại từng mốc $t_m$ (cố định giá trị biên nếu mốc nằm sát đầu/cuối bộ đệm).
2. **Cắt biên chính xác tại $t_i, t_j$:** Nội suy tuyến tính cặp $(\tilde{\boldsymbol{\omega}}, \tilde{\mathbf{a}})$ tại đúng thời điểm khung khóa $t_i$ và $t_j$ để khoảng thời gian tích phân thỏa mãn tuyệt đối $\sum_{m=0}^{N-1} \Delta t_m = t_j - t_i = \Delta t_{ij}$ với $\Delta t_m = t_{m+1} - t_m > 0$.
3. **Bảo vệ tính hợp lệ:** Bỏ qua mọi mẫu có $\Delta t_m \le 0$ hoặc chứa `NaN`/`Inf`; nếu tồn tại khoảng trống mất mẫu $\Delta t_m > \Delta t_{\text{gap,max}} = 0{,}050\text{ s}$ (50 ms), đánh dấu nhân tử IMU không hợp lệ (`imu_valid = false`) để tránh tích phân sai số lớn.

### 4.2. Đệ quy Tích phân trước, Hiệp phương sai 15×15 và 5 Ma trận Jacobian Bias

Phép đo thô trong hệ thân $\{B\}$ tuân theo:

$$\tilde{\boldsymbol{\omega}}_t = \boldsymbol{\omega}_t + \mathbf{b}_{g,t} + \boldsymbol{\eta}_{g,t}, \qquad \tilde{\mathbf{a}}_t = \mathbf{R}_t^\top (\mathbf{a}_t - \mathbf{g}^W) + \mathbf{b}_{a,t} + \boldsymbol{\eta}_{a,t}, \qquad \dot{\mathbf{b}}_g = \boldsymbol{\eta}_{bg}, \qquad \dot{\mathbf{b}}_a = \boldsymbol{\eta}_{ba}$$

Ký hiệu $(\cdot)_\times$ là ma trận phản đối xứng, $\operatorname{Exp}(\boldsymbol{\phi}), \operatorname{Log}(\mathbf{R})$ là ánh xạ mũ/logarit của $\mathrm{SO}(3)$, và Jacobian phải của $\mathrm{SO}(3)$ cùng nghịch đảo (với bảo vệ khai triển Taylor khi $\theta = \|\boldsymbol{\phi}\|_2 < 10^{-7}\text{ rad}$):

$$J_r(\boldsymbol{\phi}) = \mathbf{I}_3 - \frac{1 - \cos\theta}{\theta^2}(\boldsymbol{\phi})_\times + \frac{\theta - \sin\theta}{\theta^3}(\boldsymbol{\phi})_\times^2 \;\xrightarrow{\theta < 10^{-7}}\; \mathbf{I}_3 - \frac{1}{2}(\boldsymbol{\phi})_\times + \frac{1}{6}(\boldsymbol{\phi})_\times^2$$

$$J_r^{-1}(\boldsymbol{\phi}) = \mathbf{I}_3 + \frac{1}{2}(\boldsymbol{\phi})_\times + \left(\frac{1}{\theta^2} - \frac{1 + \cos\theta}{2\theta\sin\theta}\right)(\boldsymbol{\phi})_\times^2 \;\xrightarrow{\theta < 10^{-7}}\; \mathbf{I}_3 + \frac{1}{2}(\boldsymbol{\phi})_\times + \frac{1}{12}(\boldsymbol{\phi})_\times^2$$

Khởi tạo tại $m = 0$: $\Delta\tilde{\mathbf{R}} = \mathbf{I}_3$, $\Delta\tilde{\mathbf{v}} = \mathbf{0}$, $\Delta\tilde{\mathbf{p}} = \mathbf{0}$, $\boldsymbol{\Sigma}_{9\times 9} = \mathbf{0}_{9\times 9}$ và 5 ma trận Jacobian bias bằng $\mathbf{0}_{3\times 3}$. Tại mỗi bước $m$ có khoảng thời gian $\Delta t_m$, đặt $\hat{\boldsymbol{\omega}}_m = \tilde{\boldsymbol{\omega}}_m - \bar{\mathbf{b}}_{g,i}$, $\hat{\mathbf{a}}_m = \tilde{\mathbf{a}}_m - \bar{\mathbf{b}}_{a,i}$, $\boldsymbol{\phi}_m = \hat{\boldsymbol{\omega}}_m \Delta t_m$, $\Delta\mathbf{R}_m = \operatorname{Exp}(\boldsymbol{\phi}_m)$ và $\mathbf{J}_{r,m} = J_r(\boldsymbol{\phi}_m)$.

**Thứ tự cập nhật bắt buộc tại mỗi bước $m$** (cập nhật hiệp phương sai và Jacobian bằng trạng thái $(\Delta\tilde{\mathbf{R}}, \Delta\tilde{\mathbf{v}})$ **trước** khi tiến trạng thái sang $m+1$):

1. **Lan truyền hiệp phương sai $9\times 9$** (thứ tự khối nhiễu $[\delta\boldsymbol{\phi}, \delta\mathbf{v}, \delta\mathbf{p}]^\top$):
   $$\mathbf{A}_m = \begin{bmatrix} \Delta\mathbf{R}_m^\top & \mathbf{0} & \mathbf{0} \\ -\Delta\tilde{\mathbf{R}}(\hat{\mathbf{a}}_m)_\times \Delta t_m & \mathbf{I}_3 & \mathbf{0} \\ -\frac{1}{2}\Delta\tilde{\mathbf{R}}(\hat{\mathbf{a}}_m)_\times \Delta t_m^2 & \mathbf{I}_3 \Delta t_m & \mathbf{I}_3 \end{bmatrix}, \qquad \mathbf{B}_m = \begin{bmatrix} -\mathbf{J}_{r,m}\Delta t_m & \mathbf{0} \\ \mathbf{0} & -\Delta\tilde{\mathbf{R}}\Delta t_m \\ \mathbf{0} & -\frac{1}{2}\Delta\tilde{\mathbf{R}}\Delta t_m^2 \end{bmatrix}$$
   $$\mathbf{Q}_{d, m} = \operatorname{blkdiag}\!\left(\frac{\sigma_g^2}{\Delta t_m}\mathbf{I}_3,\; \frac{\sigma_a^2}{\Delta t_m}\mathbf{I}_3\right), \qquad \boldsymbol{\Sigma}_{9\times 9} \leftarrow \mathbf{A}_m \boldsymbol{\Sigma}_{9\times 9} \mathbf{A}_m^\top + \mathbf{B}_m \mathbf{Q}_{d, m} \mathbf{B}_m^\top$$
   *(Giữ đối xứng số học $\boldsymbol{\Sigma}_{9\times 9} \leftarrow \frac{1}{2}(\boldsymbol{\Sigma}_{9\times 9} + \boldsymbol{\Sigma}_{9\times 9}^\top)$ sau vòng lặp.)*

2. **Đệ quy 5 ma trận Jacobian hiệu chỉnh bias bậc 1** (theo thứ tự $\mathbf{p} \to \mathbf{v} \to \mathbf{R}$):
   $$\mathbf{J}_{\Delta\mathbf{p}}^{\mathbf{b}_g} \leftarrow \mathbf{J}_{\Delta\mathbf{p}}^{\mathbf{b}_g} + \mathbf{J}_{\Delta\mathbf{v}}^{\mathbf{b}_g}\Delta t_m - \frac{1}{2}\Delta\tilde{\mathbf{R}}(\hat{\mathbf{a}}_m)_\times \mathbf{J}_{\Delta\mathbf{R}}^{\mathbf{b}_g}\Delta t_m^2, \qquad \mathbf{J}_{\Delta\mathbf{p}}^{\mathbf{b}_a} \leftarrow \mathbf{J}_{\Delta\mathbf{p}}^{\mathbf{b}_a} + \mathbf{J}_{\Delta\mathbf{v}}^{\mathbf{b}_a}\Delta t_m - \frac{1}{2}\Delta\tilde{\mathbf{R}}\Delta t_m^2$$
   $$\mathbf{J}_{\Delta\mathbf{v}}^{\mathbf{b}_g} \leftarrow \mathbf{J}_{\Delta\mathbf{v}}^{\mathbf{b}_g} - \Delta\tilde{\mathbf{R}}(\hat{\mathbf{a}}_m)_\times \mathbf{J}_{\Delta\mathbf{R}}^{\mathbf{b}_g}\Delta t_m, \qquad \mathbf{J}_{\Delta\mathbf{v}}^{\mathbf{b}_a} \leftarrow \mathbf{J}_{\Delta\mathbf{v}}^{\mathbf{b}_a} - \Delta\tilde{\mathbf{R}}\Delta t_m$$
   $$\mathbf{J}_{\Delta\mathbf{R}}^{\mathbf{b}_g} \leftarrow \Delta\mathbf{R}_m^\top \mathbf{J}_{\Delta\mathbf{R}}^{\mathbf{b}_g} - \mathbf{J}_{r,m}\Delta t_m$$

3. **Cập nhật trạng thái tích phân trước (Euler rời rạc, nhất quán Đề cương §1.4):**
   $$\Delta\tilde{\mathbf{p}} \leftarrow \Delta\tilde{\mathbf{p}} + \Delta\tilde{\mathbf{v}}\Delta t_m + \frac{1}{2}\Delta\tilde{\mathbf{R}}\hat{\mathbf{a}}_m \Delta t_m^2, \qquad \Delta\tilde{\mathbf{v}} \leftarrow \Delta\tilde{\mathbf{v}} + \Delta\tilde{\mathbf{R}}\hat{\mathbf{a}}_m \Delta t_m, \qquad \Delta\tilde{\mathbf{R}} \leftarrow \Delta\tilde{\mathbf{R}}\,\Delta\mathbf{R}_m$$

4. **Lắp ghép hiệp phương sai 15×15 hoàn chỉnh** (thứ tự khối $[\delta\boldsymbol{\phi}, \delta\mathbf{v}, \delta\mathbf{p}, \delta\mathbf{b}_g, \delta\mathbf{b}_a]^\top$, khớp với vector phần dư $\mathbf{r}_{\text{imu}, ij}$):
   $$\boldsymbol{\Sigma}_{\text{imu}, ij} = \operatorname{blkdiag}\!\left(\boldsymbol{\Sigma}_{9\times 9},\; \sigma_{bg}^2 \Delta t_{ij}\mathbf{I}_3,\; \sigma_{ba}^2 \Delta t_{ij}\mathbf{I}_3\right) \in \mathbb{R}^{15\times 15}$$

### 4.3. Phần dư IMU 15 chiều, Re-propagation và Tham số Mặc định

Với lượng hiệu chỉnh $\delta\mathbf{b}_{g,i} = \mathbf{b}_{g,i} - \bar{\mathbf{b}}_{g,i}$ và $\delta\mathbf{b}_{a,i} = \mathbf{b}_{a,i} - \bar{\mathbf{b}}_{a,i}$, vector phần dư IMU 15 chiều $\mathbf{r}_{\text{imu}, ij} = [\mathbf{r}_{\Delta\mathbf{R}}^\top, \mathbf{r}_{\Delta\mathbf{v}}^\top, \mathbf{r}_{\Delta\mathbf{p}}^\top, \mathbf{r}_{\mathbf{b}_g}^\top, \mathbf{r}_{\mathbf{b}_a}^\top]^\top$ được định nghĩa:

$$\mathbf{r}_{\Delta\mathbf{R}} = \operatorname{Log}\!\left(\left[\Delta\tilde{\mathbf{R}}_{ij}\operatorname{Exp}\!\left(\mathbf{J}_{\Delta\mathbf{R}}^{\mathbf{b}_g}\delta\mathbf{b}_{g,i}\right)\right]^\top \mathbf{R}_i^\top \mathbf{R}_j\right)$$
$$\mathbf{r}_{\Delta\mathbf{v}} = \mathbf{R}_i^\top\!\left(\mathbf{v}_j - \mathbf{v}_i - \mathbf{g}^W \Delta t_{ij}\right) - \left(\Delta\tilde{\mathbf{v}}_{ij} + \mathbf{J}_{\Delta\mathbf{v}}^{\mathbf{b}_g}\delta\mathbf{b}_{g,i} + \mathbf{J}_{\Delta\mathbf{v}}^{\mathbf{b}_a}\delta\mathbf{b}_{a,i}\right)$$
$$\mathbf{r}_{\Delta\mathbf{p}} = \mathbf{R}_i^\top\!\left(\mathbf{p}_j - \mathbf{p}_i - \mathbf{v}_i \Delta t_{ij} - \frac{1}{2}\mathbf{g}^W \Delta t_{ij}^2\right) - \left(\Delta\tilde{\mathbf{p}}_{ij} + \mathbf{J}_{\Delta\mathbf{p}}^{\mathbf{b}_g}\delta\mathbf{b}_{g,i} + \mathbf{J}_{\Delta\mathbf{p}}^{\mathbf{b}_a}\delta\mathbf{b}_{a,i}\right)$$
$$\mathbf{r}_{\mathbf{b}_g} = \mathbf{b}_{g,j} - \mathbf{b}_{g,i}, \qquad \mathbf{r}_{\mathbf{b}_a} = \mathbf{b}_{a,j} - \mathbf{b}_{a,i}$$

* **Ngưỡng tích phân lại (*Re-propagation*):** Nếu trong quá trình tối ưu hóa SWF, độ lệch bias vượt ngưỡng $\|\delta\mathbf{b}_{g,i}\|_2 > 0{,}05\text{ rad/s}$ hoặc $\|\delta\mathbf{b}_{a,i}\|_2 > 0{,}5\text{ m/s}^2$, Module B hỗ trợ hàm `repropagate(new_bg, new_ba)` tích phân lại trên bộ đệm mẫu IMU thô đã lưu cho cặp khung khóa $(i, j)$.
* **Tham số cấu hình IMU mặc định (MEMS smartphone phổ thông, tinh chỉnh bằng Allan Variance ở Chặng 1):**
  * $g = 9{,}80665\text{ m/s}^2$
  * $\sigma_g = 2{,}0\times 10^{-3}\;\text{rad/(s}\cdot\sqrt{\text{Hz}}\text{)}$, $\sigma_a = 2{,}0\times 10^{-2}\;\text{m/(s}^2\cdot\sqrt{\text{Hz}}\text{)}$
  * $\sigma_{bg} = 2{,}0\times 10^{-4}\;\text{rad/(s}^2\cdot\sqrt{\text{Hz}}\text{)}$, $\sigma_{ba} = 2{,}0\times 10^{-3}\;\text{m/(s}^3\cdot\sqrt{\text{Hz}}\text{)}$

---

## 5. Khởi tạo Trạng thái, Chọn Khung khóa và Phát hiện Đứt gãy Hình học

### 5.1. Quy trình Khởi tạo Trạng thái Hai Bước (Có bảo vệ Suy biến)

Diễn ra trên cửa sổ khởi tạo đầu tiên ($0{,}3\text{–}0{,}5\text{ s}$, tối thiểu $N_{\text{imu}} \ge 50$ mẫu IMU):

1. **Bước 1 — Khởi tạo quán tính (căn chỉnh trọng trường & $\mathbf{b}_{g,0}$):**
   * **Tiêu chí gần tĩnh:** Thỏa mãn đồng thời cả ba điều kiện: (i) độ lệch chuẩn con quay $\text{std}(\tilde{\boldsymbol{\omega}}) < 0{,}02\text{ rad/s}$ và $\|\bar{\boldsymbol{\omega}}_0\|_2 < \omega_{\text{th}} = 0{,}10\text{ rad/s}$, (ii) độ lệch chuẩn gia tốc $\text{std}(\tilde{\mathbf{a}}) < 0{,}15\text{ m/s}^2$, và (iii) $|\|\bar{\mathbf{a}}_0\|_2 - g| < a_{\text{th}} = 0{,}50\text{ m/s}^2$.
   * Khi gần tĩnh: đặt $\mathbf{b}_{g,0} = \frac{1}{N}\sum \tilde{\boldsymbol{\omega}}_m$, $\hat{\mathbf{u}} = \bar{\mathbf{a}}_0 / \|\bar{\mathbf{a}}_0\|_2 = [u_x, u_y, u_z]^\top$, và xác định duy nhất ma trận xoay căn chỉnh trọng trường $\mathbf{R}_0 \hat{\mathbf{u}} = [0, 0, 1]^\top$ (khóa yaw $= 0$, không bị kỳ dị ngay cả khi úp mặt máy $u_z < 0$):
     $$\text{roll} = \operatorname{atan2}(u_y, u_z), \qquad \text{pitch} = \operatorname{atan2}\!\left(-u_x, \sqrt{u_y^2 + u_z^2}\right), \qquad \mathbf{R}_0 = \mathbf{R}_y(\text{pitch})\,\mathbf{R}_x(\text{roll})$$
     và gán $\mathbf{p}_0 = \mathbf{0}$, $\mathbf{v}_0 = \mathbf{0}$, $\mathbf{b}_{a,0} = \mathbf{0}$, $\delta t_0 = 0$.
   * Khi thiết bị đang di chuyển trên bề mặt đủ vân: ước lượng xoay tương đối $\mathbf{R}_{C_{k+1} C_k}$ từ phân rã Homography $\hat{\mathbf{H}}_{k+1,k}$ (đã chọn nghiệm khớp nhất với $\Delta\tilde{\mathbf{R}}_{C_{k+1} C_k}$ ban đầu để khử mơ hồ 2 nghiệm của mặt phẳng), giải bình phương tối thiểu tuyến tính hóa hiệu chỉnh $\delta\mathbf{b}_{g,0}$ sao cho $\mathbf{R}_{BC}\mathbf{R}_{C_{k+1} C_k}^\top \mathbf{R}_{BC}^\top \approx \Delta\tilde{\mathbf{R}}_{k,k+1}\operatorname{Exp}(\mathbf{J}_{\Delta\mathbf{R}}^{\mathbf{b}_g}\delta\mathbf{b}_{g,0})$, và khởi tạo $\mathbf{R}_0$ từ hướng gia tốc trung bình trên cửa sổ ngắn trước khi bàn giao SWF tinh chỉnh.

2. **Bước 2 — Khởi tạo mặt phẳng $\pi_0 = (\mathbf{n}_0, d_0)$ (chống suy biến đứng yên & tường trắng trơn):**
   * **Nhánh Homography RANSAC + SVD:** Chỉ kích hoạt khi thỏa mãn **đồng thời cả ba điều kiện**:
     1. Đủ kết cấu ảnh: có ít nhất `12` điểm bám có $\lambda_{\min}(\mathbf{M}_l) \ge \lambda_{\text{th}}$.
     2. **Đủ thị sai tịnh tiến sau khử quay** (tránh suy biến máy đứng yên / quay thuần túy khiến $\mathbf{H}_{ji} \in \mathrm{SO}(3)$ trả về pháp tuyến rác!): trung vị độ dịch chuyển sau khử quay $\text{median}(\|\mathbf{u}_j^l - \mathbf{u}_i^{\text{rot}, l}\|_2 \cdot f') \ge \tau_{\text{init,px}} = 8{,}0\text{ px}$.
     3. Ước lượng $\hat{\mathbf{H}}_{ji}$ bằng RANSAC 4-điểm chuẩn hóa Hartley (tối đa `200` vòng, ngưỡng sai số chiếu lại đối xứng tương đương `2,5 px`, $N_{\text{inlier}} \ge 12$, $\rho_{\text{inlier}} \ge 0{,}6$) cho phân rã giá trị kỳ dị có tách trị riêng đủ lớn ($\sigma_1 - \sigma_3 > \epsilon_{\text{svd}} = 10^{-3}$).
     * Thực hiện phân rã Homography SVD (Faugeras / Malis–Vargas, chạy `double`), lọc các nghiệm vật lý thỏa mãn **$\mathbf{n}_{C_0}^\top \mathbf{e}_3 > 0$** (`ADR-002 §1`) và độ sâu dương cho toàn bộ điểm inlier, rồi chọn nghiệm có sai lệch góc xoay $\|\operatorname{Log}(\mathbf{R}_{\text{svd}}^\top \Delta\tilde{\mathbf{R}}_{C_j C_i})\|_2$ nhỏ nhất so với IMU. Quy đổi $\mathbf{n}_0 = \mathbf{R}_{C_0}\mathbf{n}_{C_0}$.
   * **Nhánh dự phòng (Tường trắng trơn HOẶC máy đứng yên / thiếu thị sai tịnh tiến):**
     * Khởi tạo mặt phẳng vuông góc trục quang học theo đúng dấu `ADR-002 §1`:
       $$\mathbf{n}_0 = +\mathbf{R}_{C_0}\mathbf{e}_3$$
       kèm độ lệch chuẩn tiên nghiệm lớn trên không gian tiếp tuyến $\mathbb{S}^2$ ($\sigma_{\xi_0} = 20^\circ \approx 0{,}349\text{ rad}$) để SWF tự tinh chỉnh $\mathbf{n}$ ngay khi xuất hiện chuyển động ngang.
   * **Ấn định tỷ lệ mét $d_0$:** Nếu có đỉnh Sonar hợp lệ đầu tiên ($\mathrm{PSR}_0 > \mathrm{PSR}_{\min}$, `is_unclipped = 1`) từ Module A, tính $d_0 = \frac{c\hat{\tau}_{\text{echo},0}}{2} + \mathbf{n}_0^\top \mathbf{p}_{a,0}$ (với tâm âm học $\mathbf{p}_{a,0} = \mathbf{p}_0 + \mathbf{R}_0\mathbf{p}_{Ba}$; quy về $\mathbf{p}_{C_0}$ nếu chưa cấu hình $\mathbf{p}_{Ba}$). Nếu chưa có đỉnh Sonar, đặt cờ `metric_scale_initialized = false` để Module C hoàn tất neo tỷ lệ.

### 5.2. Chọn Khung khóa và Giám sát Đứt gãy Hình học (Plane-Switch)

* **Tiêu chí chọn khung khóa mới:** Khung hình hiện tại $j$ được chọn làm khung khóa tiếp theo sau khung khóa $i$ khi xảy ra **bất kỳ** điều kiện nào trong ba ngưỡng cấu hình sau:
  1. Trung vị thị sai **sau khử quay gyro** $\text{median}(\|\mathbf{u}_j^l - \mathbf{u}_i^{\text{rot}, l}\|_2 \cdot f') \ge \tau_{\text{parallax}} = 12{,}0\text{ px}$ (ngăn xoay cổ tay thuần túy sinh khung khóa vô ích).
  2. Khoảng thời gian vượt chu kỳ tối đa $\Delta t_{ij} \ge \Delta t_{\max} = 0{,}160\text{ s}$ (đồng nhịp với chu kỳ phát Sonar `160 ms` ở Module A, giữ sai số trôi IMU dưới $2\text{–}3\text{ mm}$).
  3. Số đặc trưng đang bám hợp lệ giảm xuống dưới $K_{\min} = 50$ (khi vùng nhìn vẫn đủ vân).
  * Nếu khung kế cuối không được chọn làm khung khóa, bỏ qua phép đo thị giác của khung đó và tiếp tục nối chuỗi tích phân trước IMU liên tục sang khung tiếp theo.

* **Phân tách rõ hai vai trò của tỷ lệ inlier $\rho_{\text{inlier}}$:**
  1. **Lọc outlier cục bộ (RANSAC Homography tự do):** Chạy trên các cặp điểm bám giữa $(i, j)$ (khi $N_{\text{track}} \ge 12$) để loại các điểm ngoại lai động (người đi ngang, vật cản lệch khỏi mặt tường) trước khi đẩy tập nhân tử thị giác sang Module C.
  2. **Giám sát đứt gãy hình học đổi mặt phẳng (Plane-Switch → Partial Reset):** Bắt buộc đánh giá tỷ lệ điểm bám khớp với **ma trận Homography dự đoán $\mathbf{H}_{ji}(\hat{\mathcal{X}})$ dựng từ mặt phẳng tường hiện tại $\hat{\pi} = (\hat{\mathbf{n}}, \hat{d})$** nhận phản hồi từ Module C (vì RANSAC tự do sẽ lập tức khớp bức tường phẳng mới với $\rho_{\text{inlier}} \approx 95\%$ và che giấu sự kiện đổi tường!). Một điểm $l$ được tính là inlier của tường cũ nếu sai số chiếu lại quy đổi pixel $e_{\text{px}}^l = \big\|\operatorname{diag}(f_x', f_y')\mathbf{r}_{\text{vis}, ij}^l(\hat{\mathcal{X}})\big\|_2 \le \tau_{\text{plane,px}} = 3{,}0\text{ px}$. Khi khung hình vẫn đủ vân ($\ge 12$ điểm có $\lambda_{\min}(\mathbf{M}_l) \ge \lambda_{\text{th}}$) nhưng $\rho_{\text{inlier}}^{\text{model}} < 0{,}4$ (hoặc số inlier $< 12$) liên tiếp $N_{\text{fail}} = 3$ khung khóa, Module B phát cờ `plane_switch_detected = true` sang Module C để kích hoạt **Partial Reset** (xóa $\pi_{\text{cũ}}$ và tiên nghiệm biên hóa cũ, giữ nguyên động học $(\mathbf{R}_k, \mathbf{p}_k, \mathbf{v}_k, \mathbf{b}_g, \mathbf{b}_a)$ và $\delta t$).

---

## 6. Kiến trúc C++17, Lộ trình Triển khai Hai Chặng và Tiêu chí Nghiệm thu

### 6.1. Quy chuẩn Kiến trúc `native-core/` và Ranh giới Android NDK

Tuân thủ `.agents/rules/30-cpp-numerical-jni.md`, `.agents/rules/20-kotlin-android.md` và `harness/profile.json`:
* **Thư viện & Ranh giới tầng:** Triển khai toàn bộ IC-KLT, Structure Tensor, Undistortion, RANSAC Homography + SVD và $SO(3)$ IMU Preintegration trong `native-core/` bằng **C++17 thuần túy + Eigen `5.0.1`** (tích hợp pin phiên bản qua CMake `FetchContent`, **không dùng OpenCV**, **không** `#include <android/...>`, `<jni.h>`, `<oboe/...>`).
* **Chính sách độ chính xác & ổn định số học:**
  * Bắt buộc dùng **`double` (float64)** cho $SO(3)$ IMU Preintegration, lan truyền $\boldsymbol{\Sigma}_{\text{imu}, ij}$, 5 Jacobian bias, các khối Jacobian Proposal §1.7, giải Huber-IRLS $\alpha_z$ và Homography RANSAC + SVD.
  * Dùng **`float` (float32 + ARM64 NEON)** cho kim tự tháp 3 tầng, IC-KLT $15\times 15$ và Structure Tensor (đã kiểm chứng dung sai với Python trên Golden Vectors).
  * **Cấm tuyệt đối `-ffast-math` / `-Ofast`**; kiểm tra `std::isfinite()` tại mọi cổng vào cảm biến và đầu ra trạng thái; cấp phát sẵn toàn bộ bộ nhớ làm việc (kim tự tháp, bảng gradient, workspace KLT/RANSAC/IMU) trong `Init()` — **0 cấp phát heap mỗi khung hình hay mẫu IMU**.
* **Ranh giới Android NDK (`android/app/src/main/cpp/`):**
  * Kênh Camera2 sao chép Y-plane từ `Image.planes[0]` (xử lý đầy đủ `rowStride != width` và `pixelStride`, dùng `GetDirectBufferAddress` không tạo mảng rác Java) vào bộ đệm khung định sẵn rồi gọi ngay `image.close()` trong khối `try/finally` để không nghẽn `ImageReader`.
  * Đẩy khung ảnh và mẫu IMU (trên `CLOCK_BOOTTIME`) từ `DistaCameraThread` / `DistaImuThread` sang luồng xử lý **Vision + IMU worker** qua hàng đợi vòng khóa giới hạn (chính sách `drop-oldest` cho khung hình nếu vượt tải, bộ đếm drop rõ ràng; tuyệt đối không chạy KLT trên UI thread hay Oboe RT callback).

### 6.2. Lộ trình Triển khai Hai Chặng

| Giai đoạn | Phạm vi & Mục tiêu kỹ thuật | Đầu vào & Công cụ kiểm định | Cổng hoàn thành (Gates) |
| :--- | :--- | :--- | :--- |
| **Chặng 1: Python Offline (`research/`)** | Cài đặt và kiểm chứng độc lập: quy đổi $\mathbf{K}_{\text{sensor}} \to \mathbf{K}_{\text{stream}}$ + undistort, kim tự tháp + IC-KLT 2-DoF + FB check, Structure Tensor, khử quay $\Delta\tilde{\mathbf{R}}$ + $\alpha_z$, RANSAC Homography + SVD, $SO(3)$ IMU Preintegration + ghép luồng bất đồng bộ + 5 Jacobian bias + Jacobian trạng thái Proposal §1.7, khởi tạo 2 bước & phát hiện đổi tường. | **Dữ liệu tổng hợp 6-DoF có kiểm soát** (đứng yên, tiến/lùi, xoay cổ tay thuần túy, tường trắng trơn, đổi mặt phẳng, `seed` cố định) + **log tĩnh thật `realme RMX3461`** từ Module D (`camera_luma.bin`, `camera_frames.csv`, `imu.csv`, `session_meta.json`). *(Log di chuyển/đổi tường thật sẽ kiểm chứng bổ sung ngay khi thu xong.)* | Vượt qua toàn bộ cổng định lượng tại §6.3; `python3 harness/runner.py run python` đạt `PASS` (`ruff`, `mypy --strict`, `pytest` 0 skipped); xuất `research/golden_vectors/module_b_vio_frontend.json`. |
| **Chặng 2: C++17 NDK (`native-core/` & `android/`)** | Đóng gói lõi Module B vào `native-core/` (C++17 + Eigen `5.0.1`, zero-alloc, tối ưu NEON cho KLT/kim tự tháp) và nối cầu JNI/worker opt-in trên `arm64-v8a`. | Golden Vectors từ Chặng 1; `clang-format`, `clang-tidy 23.1.8`, GTest dưới **ASan + UBSan**, `:app:assembleDebug`, kiểm tra `zipalign -P 16` & 16 KB ELF. | `python3 harness/runner.py run ci` đạt `PASS` toàn bộ 3 tầng (`python`, `native_host`, `android`), khớp Golden Vector trong dung sai §6.3, `0` lỗi ASan/UBSan và hoàn tất **Independent Audit** trên đúng commit SHA. |

### 6.3. Ngân sách Tính toán và Tiêu chí Nghiệm thu Định lượng (Phạm vi Module B)

Ngân sách tính toán trên 1 nhân CPU ARM Cortex-A7x (`arm64-v8a`, C++17 + NEON, đo kiểm trên thiết bị thật ở Chặng 2 / Stage 4):
* **Khối Kim tự tháp 3 tầng + IC-KLT ($K = 100$, $15\times 15$) + Structure Tensor:** **$2{,}5\text{–}5{,}0\text{ ms}$ / khung hình**.
* **Khối $SO(3)$ IMU Preintegration ($200\text{–}400\text{ Hz}$):** **$< 0{,}2\text{ ms}$ / khung khóa** ($O(1)$ mỗi mẫu).

Module B được nghiệm thu bàn giao cho Module C khi đạt đầy đủ bộ chỉ số định lượng dưới đây (lưu ý: các phép đối chứng toàn hệ thống với **VIO thuần Baseline B2** và **ARCore Depth API Baseline B5** ở cự ly $0{,}4\text{–}4{,}0\text{ m}$ thuộc phạm vi nghiệm thu tích hợp sau khi có SWF Backend ở Module C / Stage 3–4):

| Hạng mục kiểm định | Kịch bản & Điều kiện | Tiêu chí đạt chuẩn (Gate) |
| :--- | :--- | :--- |
| **Bám đặc trưng IC-KLT** | Ảnh mặt phẳng tổng hợp biến đổi Homography biết trước (tịnh tiến + xoay + thay đổi độ sáng AE $\pm 15\%$). | Sai số bám cận pixel $\text{RMSE} < 0{,}15\text{ px}$; kiểm tra Forward–Backward loại sạch điểm che khuất/rớt biên; phân bố lưới không dồn cục. |
| **Khử quay gyro & $\alpha_z$** | (a) Xoay cổ tay thuần túy $30^\circ\text{–}90^\circ/\text{s}$; (b) Tiến/lùi thẳng $0{,}1\text{–}0{,}5\text{ m/s}$ kèm xoay. | (a) Quang lưu dư sau khử quay $< 0{,}2\text{ px/khung}$, $|\alpha_z| < 0{,}02\text{ s}^{-1}$; (b) Tách đúng dấu $\alpha_z > 0$ khi tiến, $\alpha_z < 0$ khi lùi, sai số tương đối $< 10\%$. |
| **Suy biến kết cấu (Structure Tensor)** | Ảnh tường trắng trơn có nhiễu cảm biến ($\sigma_I \approx 1{,}5\text{–}2{,}5$) vs ảnh tường có vân. | Loại bỏ $100\%$ điểm trên tường trắng trơn ($\lambda_{\min} < \lambda_{\text{th}} \implies \mathbf{I}_{\text{vis}} = \mathbf{0}$); giữ đủ điểm ổn định trên vùng giàu vân. |
| **Tích phân trước IMU trên $\mathrm{SO}(3)$** | Chuyển động 6-DoF bất đồng bộ `acc`/`gyro` có biến thiên $\Delta t_m$, kiểm thử sai phân hữu hạn & Monte-Carlo hiệp phương sai. | $\|\Delta\mathbf{R}^\top\Delta\mathbf{R} - \mathbf{I}\|_F < 10^{-12}$, $\det(\Delta\mathbf{R}) = +1 \pm 10^{-12}$; $\boldsymbol{\Sigma}_{\text{imu}, ij}$ đối xứng và nửa xác định dương ($\lambda_{\min} \ge 0$); sai phân hữu hạn trung tâm cho **5 Jacobian bias + toàn bộ Jacobian trạng thái $\mathbf{r}_{\text{imu}}, \mathbf{r}_{\text{vis}}$** đạt sai số tối đa **$< 10^{-6}$**. |
| **Khởi tạo & Đổi mặt phẳng** | (a) Tường đủ vân có thị sai; (b) Tường đủ vân đứng yên/quay thuần túy; (c) Tường trắng trơn; (d) Xoay sang tường thứ hai. | (a) Sai số góc pháp tuyến $\mathbf{n}_0$ $< 1{,}5^\circ$ (không nhiễu $< 0{,}1^\circ$), chọn đúng nghiệm $\mathbf{n}_{C_0}^\top\mathbf{e}_3 > 0$; (b, c) Tự động fallback về $\mathbf{n}_0 = +\mathbf{R}_{C_0}\mathbf{e}_3$; (d) Kích hoạt `plane_switch_detected` sau đúng $N_{\text{fail}} = 3$ khung khóa khi đánh giá trên $\mathbf{H}_{ji}(\hat{\mathcal{X}})$. |
| **Tương đương Golden Vector (Python ↔ C++17)** | Chạy bộ vector chuẩn `module_b_vio_frontend.json` trên host Linux dưới `ASan + UBSan`. | Khối `float64` (IMU Preintegration, $\boldsymbol{\Sigma}_{15\times 15}$, Jacobians, Homography SVD, $\alpha_z$): `atol <= 1e-10`, `rtol <= 1e-9`; khối `float32` (kim tự tháp, IC-KLT, Structure Tensor): tọa độ bám `atol <= 1e-3 px`, $\lambda_{\min}$ `rtol <= 1e-4`; `0` lỗi ASan/UBSan. |
