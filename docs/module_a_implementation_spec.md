# Đặc tả Kỹ thuật Triển khai Module A — Xử lý Tín hiệu Sonar Chủ động (Active Sonar DSP)

Tài liệu này xác lập đặc tả kỹ thuật đầy đủ cho việc thiết kế, kiểm chứng và đóng gói **Module A (Active Sonar DSP)** trong hệ thống đo khoảng cách bề mặt đa cảm biến trên thiết bị Android. Kế thừa trực tiếp luồng dữ liệu âm thanh thô sạch từ Module D (Google Oboe / AAudio), Module A đảm nhiệm vai trò biến cặp loa và micro phổ thông thành cảm biến đo khoảng cách vật lý tuyệt đối theo đơn vị mét, hoạt động độc lập ngay cả trước các bề mặt tường trắng trơn hoặc trong điều kiện thiếu sáng hoàn toàn.

---

## 1. Phạm vi Chức năng và Hợp đồng Dữ liệu Liên Module

Trong kiến trúc bốn khối của hệ thống, Module A nằm giữa tầng giao tiếp phần cứng (Module D) và bộ giải tối ưu hợp nhất phi tuyến trên cửa sổ trượt (Module C — SWF Backend). Khác với kênh thị giác – quán tính (Module B) vốn chỉ cung cấp chuyển động tương đối và dễ suy biến khi thiếu vân ảnh, Module A đóng vai trò mỏ neo tỉ lệ mét tuyệt đối giúp chặn sai số trôi tích lũy của IMU. Để các module có thể phát triển và kiểm thử độc lập, ranh giới dữ liệu vào và ra của Module A được khóa chặt theo hợp đồng giao diện dưới đây.

| Thành phần giao tiếp | Nguồn / Đích | Định dạng & Thông số kỹ thuật | Yêu cầu đồng bộ & Chất lượng |
| :--- | :--- | :--- | :--- |
| **Đầu vào âm thanh thô** | Từ Module D (`Oboe / AAudio`) | Luồng `PCM` đơn kênh (mono), tần số lấy mẫu $f_s = 48000\text{ Hz}$, chế độ `InputPreset::Unprocessed`. | Không rớt mẫu (`dropped_samples = 0`), không `xruns`, gắn nhãn thời gian phần cứng thống nhất trên miền **`CLOCK_BOOTTIME`** (ns) theo `ADR-001 §4`. |
| **Tham số hiệu chuẩn vật lý** | Cấu hình thiết bị & cảm biến | Khoảng cách vật lý loa–micro $d_{sm}$ (ví dụ $0{,}14\text{ m}$ trên `realme RMX3461`), nhiệt độ môi trường $T\;[^\circ\text{C}]$. | Tính vận tốc âm thanh theo $c(T) = 331{,}3 + 0{,}606\,T\;\text{m/s}$ (ví dụ $343\text{ m/s}$ tại $20^\circ\text{C}$, $346{,}45\text{ m/s}$ tại $25^\circ\text{C}$). |
| **Đầu ra ứng viên độ trễ** | Đẩy sang Module C (qua hàng đợi khóa vòng) | Tập ứng viên $\{(\hat{\tau}_{k,j}, \mathrm{PSR}_{k,j})\}$ kèm mốc thời gian khung đo $t_k$ và ước lượng vận tốc hướng tâm $v_r$. | Chỉ số chất lượng đỉnh $\mathrm{PSR}_{k,j}$ dùng để điều chỉnh trọng số hiệp phương sai thích nghi và lọc đa đường. |
| **Cờ trạng thái lỗi (Clipping Gate)** | Đẩy sang Module C | Cờ nhị phân `is_unclipped` ($I_{\text{valid}} = \mathbb{I}(\max_n |y[n]| < 0{,}95\,A_{\max})$, tương đương $I_{\text{clip}} = 1 - I_{\text{valid}}$) báo hiệu bão hòa bộ chuyển đổi ADC. | Khi `is_unclipped = 0` ($I_{\text{clip}} = 1$), Module C tự động loại bỏ phép đo âm thanh ở chu kỳ $k$ và chuyển sang giữ nhịp bằng kênh Visual–Inertial. |

---

## 2. Đặc tả Dạng sóng Phát và Cấu hình Tham số Chuẩn

Thiết kế dạng sóng phát của Module A phải giải quyết đồng thời hai mâu thuẫn vật lý: tích lũy đủ năng lượng xung để vượt qua nền ồn phòng mà không làm bè rộng đỉnh tương quan (giảm độ phân giải tách tia), đồng thời khử sai số dịch đỉnh do hiệu ứng Doppler khi người dùng cầm điện thoại di chuyển nhẹ. Hệ thống sử dụng cặp xung điều chế tần số tuyến tính ngược dấu (**Up–Down LFM Chirp**) trong dải cận siêu âm $[f_0, f_0 + B]$ với cửa sổ làm mượt $w(t)$ dạng Hann nhằm nén thấp búp phụ.

Đối với xung quét lên $s_+(t)$ và xung quét xuống $s_-(t)$ có độ dài $T$ và tốc độ quét $\mu = B / T$, dạng sóng phát được định nghĩa như sau:

$$s_{+}(t) = w(t)\cos\!\left(2\pi\!\left(f_0 t + \frac{1}{2}\mu t^2\right)\right), \qquad s_{-}(t) = w(t)\cos\!\left(2\pi\!\left((f_0 + B)t - \frac{1}{2}\mu t^2\right)\right), \quad 0 \le t \le T$$

Dựa trên kết quả kiểm định phần cứng và đối chiếu cấu hình giữa APK thực tế với bộ kiểm thử Python trong báo cáo nghiệm thu Module D trên thiết bị `realme RMX3461` (Android 11, `arm64-v8a`), bộ tham số chuẩn cho Module A được chốt theo bảng sau. Khi triển khai trên dòng máy Android mới, hệ thống sử dụng cấu hình quét đáp tuyến (`15000–22000 Hz`, `sweep_duration_s = 0.100 s`) để xác định lại tuyến phần cứng và dải băng thông tối ưu.

| Tham số | Giá trị chuẩn (đã đồng bộ) | Miền tinh chỉnh (Ablation / Tuning) | Ý nghĩa kỹ thuật & Ghi chú thực nghiệm |
| :--- | :--- | :--- | :--- |
| **Tuyến phần cứng (`Route`)** | `out_id = 3`, `in_id = 19` | Đo lại đáp tuyến `15–22 kHz` theo từng dòng máy | Cho mức phản xạ tường mạnh hơn `14–21 dB` và độ trùng khớp Up/Down cao hơn hẳn tuyến `out_id = 2, in_id = 21`; đàm phán `AAudio` đạt `exclusive_input = true`, `exclusive_output = false`, `input_burst = 96`, `output_burst = 192`. |
| **Dải tần quét ($[f_0, f_0 + B]$)** | $16000\text{–}20000\text{ Hz}$ ($B = 4000\text{ Hz}$) | Tùy chọn `15–22 kHz` tùy suy hao loa | Nằm trên ngưỡng phổ tiếng nói (`85 Hz–4 kHz`), tiếng quạt và động cơ (`< 3–5 kHz`), cho độ phân giải Rayleigh $\Delta R \approx 4{,}29\text{ cm}$. |
| **Độ dài xung ($T$)** | $0{,}040\text{ s}$ (`40 ms`) | $T \in \{20, 30, 40\}\text{ ms}$ | Tích thời gian–băng thông $T \cdot B = 160$, đạt độ lợi nén xung $G_{\text{MF}} \approx 22{,}04\text{ dB}$. |
| **Khoảng nghỉ giữa hai xung** | $0{,}040\text{ s}$ (`40 ms`) | Cố định theo chu kỳ | Tách biệt rõ đáp ứng của nhánh Up-Chirp và Down-Chirp trên cùng khung đệm thu. |
| **Chu kỳ lặp cặp xung ($T_{\text{PRI}}$)** | $0{,}160\text{ s}$ (`160 ms`, `7680` mẫu) | Đủ lớn để tránh chồng lấn đuôi vang | Tương ứng nhịp phát `6,25 Hz`, đảm bảo cự ly đo đơn trị vượt xa phạm vi `0,3–4,0 m`. |
| **Biên độ phát (`amplitude`)** | `0.8` (trên thang chuẩn hóa) | Tăng nhẹ âm lượng media khi thu dataset | Thực nghiệm Module D ghi nhận `max_abs_amplitude` thu về chỉ quanh `0,013–0,019` (tối đa `0,085`, ~`-36 dBFS`), còn dư nhiều khoảng trống tới ngưỡng clipping `0,95`. |
| **Số xung gộp trung vị ($M$)** | Thích nghi: $M = 5$ (tĩnh), $M = 1$ (di chuyển) | $M \in \{1, 3, 5\}$ theo trạng thái chuyển động | Ở trạng thái tĩnh ($|v_r| \le 0{,}05\text{ m/s}$), gộp trung vị $M=5$ triệt tạp âm xung đột ngột và tăng độ lợi `5–7 dB`. Khi di chuyển ($|v_r| > 0{,}05\text{ m/s}$), giảm về $M=1$ (hoặc bù dịch trễ theo $\hat{v}_r$) để tránh trôi đỉnh qua $0{,}64\text{ s}$ làm trung vị xóa mất tường thật. |

---

## 3. Kiến trúc Chuỗi Xử lý Tín hiệu Số (DSP Pipeline)

Toàn bộ quá trình biến đổi từ mảng mẫu `PCM 48 kHz` sang tập ứng viên độ trễ sạch được tổ chức thành bảy bước nối tiếp. Cấu trúc này tách biệt rạch ròi giữa khâu lọc nhiễu băng thông hẹp, khâu nén xung tạo đỉnh, khâu hiệu chuẩn trễ hệ điều hành và khâu tách đỉnh đa đường.

1. **Kiểm tra bão hòa ADC (Clipping Gate — trên tín hiệu thô):** Quét biên độ cực đại trên khung mẫu thô $y[n]$ trước lọc để tính cờ `is_unclipped` ($I_{\text{valid}} = \mathbb{I}(\max_n |y[n]| < 0{,}95\,A_{\max})$, tương đương cờ lỗi $I_{\text{clip}} = \mathbb{I}(\max_n |y[n]| \ge 0{,}95\,A_{\max})$). Nếu xảy ra bão hòa (`is_unclipped = 0` / $I_{\text{clip}} = 1$, do gió thổi trực tiếp vào micro hoặc tiếng động cực lớn tạo sóng hài giả tràn vào dải siêu âm), khung dữ liệu bị loại bỏ ngay lập tức.
2. **Lọc thông dải, Nén xung song song & Đường bao giải tích thống nhất trên miền FFT (Band-pass + Matched Filter + Hilbert Envelope):** Để bảo đảm khớp số học tuyệt đối (Golden Vector) giữa Python (`np.fft`) và C++17 thời gian thực (`PFFFT`) — tránh sai lệch giữa lọc hai chiều không nhân quả `sosfiltfilt` và lọc nhân quả IIR — toàn bộ khâu lọc dải $[f_0, f_0 + B]$ (`16–20 kHz`), tương quan chéo với hai mẫu Up-Chirp / Down-Chirp và trích xuất đường bao giải tích $E[n] = |\tilde{y}_{\text{mf}}[n]|$ được gộp thành **một lượt xử lý khung cố định trên miền FFT** với kích thước có đệm 0 đủ lớn cho tích chập tuyến tính không chồng lấp vòng (`N_fft = 8192` cho mỗi nửa chu kỳ / overlap-save, hoặc `N_fft = 16384` cho trọn chu kỳ `7680` mẫu + `1920` mẫu chirp = `9599` mẫu): nhân phổ tín hiệu với mặt nạ thông dải `16–20 kHz`, nhân liên hợp phổ xung mẫu, và nhân đôi nửa phổ tần số dương (biến đổi Hilbert trên cùng bước IFFT) để lấy biên độ đường bao phức. *(Lưu ý: `sonar_verify.py` offline vẫn giữ nhánh `sosfiltfilt` phục vụ tương thích ngược, nhưng chuỗi xử lý Module A chuẩn dùng chung nhân FFT cố định giữa Python và C++.)*
3. **Chế độ tương quan tổng quát tùy chọn (GCC-PHAT):** Trong kịch bản thí nghiệm SNR rất thấp ở Chặng 1, bộ lọc miền tần số cho phép bật chuẩn hóa biên độ phổ (GCC-PHAT / Eckart) trước bước IFFT để đánh giá ablation về độ ổn định đỉnh trễ.
4. **Gộp trung vị đa xung thích nghi chuyển động (Motion-Adaptive Median Stacking):** Trên chu kỳ lặp $T_{\text{PRI}} = 160\text{ ms}$, do 5 chu kỳ trải dài $4 \times 0{,}160 = 0{,}64\text{ s}$ (ở $v_r = 0{,}25\text{ m/s}$ đỉnh tường trôi tới $16\text{ cm} > \mathrm{FWHM}_0 \approx 11{,}22\text{ cm}$), nếu lấy trung vị cứng $M = 5$ khi đang cầm máy di chuyển sẽ làm biến mất đỉnh tường thật. Do đó Module A áp dụng cơ chế thích nghi: giữ $M = 3\text{–}5$ khi thiết bị gần tĩnh ($|v_r| \le 0{,}05\text{ m/s}$ theo IMU/Doppler) để triệt tạp âm xung tức thời; khi đang di chuyển ($|v_r| > 0{,}05\text{ m/s}$), tự động hạ về $M = 1$ (tận dụng năng lượng lớn sẵn có của chirp `40 ms`, mạnh hơn `+9 dB` so với chirp `5 ms` cũ) hoặc bù dịch lag $\Delta\tau_m = -2\hat{v}_r m T_{\text{PRI}}/c$ trước khi lấy trung vị.
5. **Khử trễ Android bằng đường truyền trực tiếp (Direct-Path Calibration):** Theo nguyên lý tự thu (*BeepBeep*), đỉnh đầu tiên có năng lượng vượt trội $\tau_{\text{dp}}$ luôn ứng với sóng truyền thẳng từ loa qua vỏ máy tới micro trên quãng đường cố định $d_{sm}$, qua đó hấp thụ toàn bộ độ trễ bộ đệm ngẫu nhiên của hệ điều hành Android. Hệ thống lấy $\tau_{\text{dp}}$ làm mốc $t = 0$ và cắt bỏ vùng cửa sổ ngay sau $\tau_{\text{dp}}$ (tăng tham số `direct_path_exclusion_s` từ `0,9 ms` lên `1,5 ms` để loại triệt để đuôi ring-down quanh `0,227–0,230 m` đã quan sát thấy trên thực nghiệm).
6. **Phát hiện đỉnh thích nghi OS-CFAR, NMS và Đánh giá chất lượng PSR:** Áp dụng bộ phát hiện ngưỡng thích nghi phi tham số theo thống kê thứ tự (**OS-CFAR**) trên đường bao tương quan chéo sau vùng loại trừ Direct Path với hợp đồng tham số khóa sẵn giữa Python và C++:
   - Nửa cửa sổ bảo vệ (guard cells): $G = 32$ mẫu (`~0,67 ms`, bao trọn búp chính Hann $\mathrm{FWHM}_0 = 31{,}09$ mẫu).
   - Tổng số ô tham chiếu hai bên: $N_{\text{ref}} = 256$ mẫu (`128` mẫu mỗi bên, bỏ qua vùng chạm Direct Path).
   - Hạng thống kê thứ tự: $k = \lfloor 0{,}75\,N_{\text{ref}} \rfloor = 192$ (miễn nhiễm với tối đa $N_{\text{ref}} - k = 64$ ô clutter mạnh lân cận, tránh *Target Masking*).
   - Ngưỡng phát hiện $E[n] > \alpha \cdot E_{(k)}[n]$ (giá trị hiệu chuẩn thực nghiệm ở Chặng 1 trên `out3_in19`: $\alpha = 1{,}30$, đạt `5/5` mốc `0,5–2,5 m`, `0` báo giả `< 0,28 m`), tiếp theo là triệt cực đại cục bộ **NMS** với bán kính tối thiểu `24` mẫu (`0,5 ms`), giữ tối đa $J_{\max} = 8$ ứng viên mạnh nhất mỗi nhánh Up/Down.
   - Mỗi ứng viên được gán chỉ số tỷ số đỉnh trên búp phụ (**PSR** bền vững theo median/MAD như `compute_psr()`):

$$\mathrm{PSR}_{k,j} = \frac{P(\tau_{k,j}) - \mu_{\text{side}}}{\sigma_{\text{side}}}$$

7. **Nội suy cận mẫu, Ghép cặp Up–Down thích nghi Doppler và Tính TOA:** Tại tần số $48\text{ kHz}$, khoảng cách giữa hai mẫu liên tiếp tương ứng bước lượng tử hóa $\Delta d_s = \frac{c}{2 f_s} \approx 3{,}57\text{ mm}$ (tại $c = 343\text{ m/s}$). Để khắc phục tổn thất lệch mẫu (*Straddle Loss*) và đạt độ phân giải đọc đỉnh dưới `1 mm`, hệ thống khớp parabol qua ba điểm quanh chỉ số cực đại $n^*$:

$$\hat{n} = n^* + \frac{E[n^*-1] - E[n^*+1]}{2\big(E[n^*-1] - 2E[n^*] + E[n^*+1]\big)}, \qquad \hat{\tau} = \frac{\hat{n}}{f_s}$$

   Khi thiết bị di chuyển với vận tốc hướng tâm tiếp cận tường $v_r = -\dot{d}_\perp = +\mathbf{n}^\top \mathbf{v}_k$ (dương khi tiến **lại gần** tường), sai số dịch đỉnh trên hai xung mang dấu đối lập $\Delta \tau_D^\pm \approx \mp \frac{f_c}{\mu} \frac{2 v_r}{c}$ (với $f_c = f_0 + B/2 = 18\text{ kHz}$, $\mu = B/T = 100\text{ kHz/s}$), khiến hai đỉnh Up và Down của cùng một bức tường tách nhau một khoảng $|\tau^- - \tau^+| \approx 2{,}08\text{ ms} \cdot |v_r|$ (tức `~1,04 ms ≈ 50 mẫu ≈ 18 cm` ngay ở $v_r = 0{,}5\text{ m/s}$). Do đó, khâu **ghép cặp đa ứng viên Up–Down** duyệt các cặp $(\tau_i^+, \tau_j^-)$ thỏa mãn cửa sổ vận tốc tối đa $|\tau_j^- - \tau_i^+| \le \Delta\tau_{\text{pair,max}} = 2{,}5\text{ ms}$ (`120` mẫu, bao phủ $|v_r| \le 1{,}2\text{ m/s}$), ưu tiên cặp có tỷ số biên độ nhất quán và $|\tau_j^- - \tau_i^+|$ nhỏ nhất (hoặc gần dự đoán $\hat{v}_r$ từ IMU), xuất tối đa $J_{\max} = 8$ ứng viên đã ghép cặp sang Module C. Với mỗi cặp hợp lệ, thời gian bay hiệu dụng $\tau_{\text{echo},k}$ triệt tiêu sai số Doppler bậc nhất và ước lượng vận tốc hướng tâm $v_r$ được tính theo:

$$\tau_{\text{echo},k} = \frac{\tau_k^+ + \tau_k^-}{2} - \tau_{\text{dp}} + \frac{d_{sm}}{c}, \qquad \hat{v}_r = \frac{(\tau_k^- - \tau_k^+)\,\mu\,c}{4 f_c}$$

---

## 4. Chiến lược Xử lý Đa đường, Che lấp và Giới hạn Vật lý

Kết quả thực nghiệm từ Module D và phân tích ngân sách liên kết âm học chỉ ra hai thách thức cốt lõi khi đưa bộ lọc ra môi trường phòng thực tế: hiện tượng che lấp bởi tia rò trực tiếp và sự xuất hiện của các đỉnh phản xạ ký sinh (clutter) từ bàn ghế hoặc vật cản xung quanh. Về mặt ngân sách năng lượng, một máy Android phổ thông phát ở dải `16–20 kHz` đạt tầm giới hạn thuần năng lượng khoảng `10,3 m` (đơn xung) và `13,5 m` (khi gộp $M = 5$ xung), nhưng tầm đo ổn định thực tế chỉ rơi vào khoảng `3,5–6 m` do bị chi phối bởi đa đường và che lấp Direct Path. Thiết kế của Module A xử lý các hiện tượng này dựa trên bốn cơ chế phòng vệ định lượng.

Thứ nhất, trong kịch bản minh họa ngân sách liên kết (giả định $d_{sm} = 0{,}12\text{ m}$ — với `realme RMX3461` giá trị cấu hình thực tế là $d_{sm} = 0{,}14\text{ m}$), suy hao không khí $\alpha_{\text{air}} = 0{,}4\text{ dB/m}$, suy hao phản xạ tường $L_\Gamma = 1{,}5\text{ dB}$ và suy hao định hướng loa đáy $L_{\text{dir}} = 6\text{ dB}$, tín hiệu rò trực tiếp mạnh hơn tín hiệu dội từ bức tường phẳng tới `32,7 dB` ở cự ly `1,0 m`, `43,9 dB` ở `3,0 m` và lên tới `54,4 dB` ở `7,0 m`. Vì vậy, cửa sổ cắt `direct_path_exclusion_s = 1,5 ms` là điều kiện bắt buộc để búp phụ và đuôi dao động của tia rò trực tiếp không tạo báo giả như trường hợp sai số `-77 cm` và `-127 cm` từng ghi nhận trên tuyến `out_id = 2, in_id = 21`.

Thứ hai, trong báo cáo Module D, kiểm tra tự động `sonar_verify` (không truyền Ground Truth) mới đạt `1/5` trên tuyến `out_id = 3, in_id = 19` do xuất hiện một đỉnh phản xạ phụ cố định ở vùng `0,75–0,96 m` (mức `-16` đến `-23 dB` so với Direct Path) lấn át đỉnh tường thật khi tường ở cự ly `1,5–2,5 m` (nơi tỷ số `peak / median` giảm xuống `1,4–4,4×`; lưu ý phân biệt chỉ số `peak / median` này với z-score $\mathrm{PSR} = (P - \mu_{\text{side}})/\sigma_{\text{side}}$ dùng cho ngưỡng `min_wall_psr = 5,0` trong `sonar_verify.py`). Việc sử dụng **OS-CFAR** thay cho CA-CFAR truyền thống giúp ngưỡng nhiễu cục bộ không bị kéo vọt lên khi có một đỉnh đa đường mạnh nằm sát bên, bảo toàn được tập ứng viên tường thật để chuyển sang tầng lọc dẫn đường bằng chuyển động (Motion-Guided Gating) ở Module C. Đồng thời, nếu PSR tụt xuống dưới ngưỡng an toàn (ví dụ dưới `8 dB`), hệ thống tăng phương sai nhiễu $R_{\text{sonar}}$ lên cực đại để nhường quyền dẫn đường cho kênh hình ảnh.

Thứ ba, khi độ rộng nửa cực đại của búp chính quanh cổng tìm kiếm bị giãn bất thường ($\mathrm{FWHM} > 1{,}3\,\mathrm{FWHM}_0$, trong đó giá trị chuẩn của tự tương quan chirp Hann `40 ms`, `16–20 kHz` đã kiểm chứng số học là $\mathrm{FWHM}_0 = 31{,}09\text{ mẫu} \approx 0{,}648\text{ ms} \approx 11{,}22\text{ cm}$ tại $25^\circ\text{C}$), tín hiệu đang chịu hiện tượng hai tia phản xạ chồng lấp dưới ngưỡng tách tia. Lúc này, Module A kích hoạt nhánh tách tia thưa bằng thuật toán **Complex Orthogonal Matching Pursuit (Complex OMP)** trên **tín hiệu giải tích phức** $\tilde{\mathbf{y}}_{\text{gate}} \in \mathbb{C}^{L}$ với từ điển mẫu xung giải tích dịch trễ trên lưới mịn $\tilde{\mathbf{\Phi}} = [\tilde{\mathbf{s}}(\tau_1), \dots, \tilde{\mathbf{s}}(\tau_G)] \in \mathbb{C}^{L \times G}$ ($G \approx 50\text{–}100$ điểm trong cửa sổ cổng), dừng sớm tại tối đa $S_{\max} = 3$ tia hoặc khi năng lượng phần dư giảm dưới ngưỡng $\epsilon_{\text{res}}$ (ví dụ $\|\mathbf{r}\|_2 / \|\tilde{\mathbf{y}}_{\text{gate}}\|_2 < 0{,}15$):

$$\hat{\boldsymbol{\alpha}} = \arg\min_{\boldsymbol{\alpha} \in \mathbb{C}^{G}} \frac{1}{2}\|\tilde{\mathbf{y}}_{\text{gate}} - \tilde{\mathbf{\Phi}}\boldsymbol{\alpha}\|_2^2 \quad \text{s.t.} \quad \|\boldsymbol{\alpha}\|_0 \le S_{\max} = 3$$

Việc sử dụng biểu diễn giải tích phức (tương đương cặp nguyên tử trực giao I/Q $[\cos, \sin]$ tại mỗi độ trễ $\tau_g$) giúp phép tách tia miễn nhiễm hoàn toàn với độ lệch pha sóng mang bất kỳ $\phi_i \in [0, 2\pi)$ do bề mặt tường và khoảng cách lẻ bước sóng gây ra — tránh lỗi rớt đỉnh khi pha phản xạ trực giao $90^\circ$ so với xung mẫu thực. *(Lưu ý: đây là dạng thực thi tham lam dừng sớm của bài toán khôi phục thưa $L_1$ trong Đề cương §1.2, không cần tham số chính quy hóa $\lambda_1$.)*

Ngoài ra, đối với các bài toán cần bám chuyển động tương đối ở mức milimét, hệ thống có thể mở rộng thêm nhánh theo dõi độ xoay pha trên từng tap của đáp ứng xung kênh (CIR) theo hướng tiếp cận của *Strata* và *LLAP*, tận dụng bước sóng ngắn $\lambda \approx 1{,}9\text{ cm}$ ở dải $17\text{–}18\text{ kHz}$ để bổ trợ cho phép đo thời gian bay tuyệt đối.

---

## 5. Lộ trình Triển khai Kỹ thuật (Từ Python Offline đến C++17 NDK)

Để tránh rủi ro vừa gỡ lỗi thuật toán DSP vừa gỡ lỗi bộ nhớ thời gian thực trên thiết bị di động, việc triển khai Module A được chia thành hai chặng nối tiếp nhau một cách nghiêm ngặt.

### 5.1. Chặng 1 — Triển khai và Tinh chỉnh Offline trên Python (`dista_research`)

Chặng đầu tiên sử dụng trực tiếp các tập log thật (`WAV 48 kHz UNPROCESSED` kèm `session_meta.json` và thước đo chuẩn laser) thu được từ Module D để kiểm chứng độc lập từng khối thuật toán trên máy tính. Trong giai đoạn này, các tham số cốt lõi được tinh chỉnh dựa trên dữ liệu thực nghiệm trước khi đóng băng logic.

| Công việc trọng tâm (Chặng 1) | Đầu vào kiểm chứng | Tiêu chí hoàn thành |
| :--- | :--- | :--- |
| **Hiệu chỉnh ngưỡng cắt Direct Path & PSR** | Dữ liệu `out3_in19` (`0,5–2,5 m`) và dữ liệu thu mới (`3,0 m`, tăng âm lượng loa). | Cập nhật `direct_path_exclusion_s = 1,5 ms`, loại bỏ báo giả `0,23 m`; kiểm tra độ nhạy `min_wall_psr` khi có vật cản vùng `0,75–0,96 m`. |
| **Kiểm chứng bù Doppler Up–Down Chirp** | Dữ liệu di chuyển tay chậm ($0{,}1\text{–}0{,}5\text{ m/s}$) trên `out3_in19`. | Sai số dịch đỉnh giữa Up-Chirp và Down-Chirp triệt tiêu khi lấy trung bình; kiểm chứng ước lượng $v_r$ từ hiệu $\tau_k^- - \tau_k^+$. |
| **Kiểm chứng OMP & Gộp đa xung** | Kịch bản vật cản đặt sát tường ($< 4{,}3\text{ cm}$) và kịch bản tạp âm xung nhọn. | OMP dừng sớm tại $S = 3$ tách đúng đỉnh tường; gộp trung vị $M \in \{3, 5, 8\}$ dập tắt báo giả từ tiếng vỗ tay/va chạm. |
| **Đối chiếu cận lý thuyết CRLB / ZZB** | Dữ liệu mô phỏng Monte-Carlo (`-5` đến `+25 dB` SNR) và log thật. | Ở vùng $\chi_{\text{out}} \ge 16\text{ dB}$, đường RMSE thực nghiệm bám sát cận CRLB ($\sim 2{,}36\text{ mm}$ tại $20\text{ dB}$ SNR). |

### 5.2. Chặng 2 — Đóng gói Thời gian thực trên C++17 (Android NDK)

Sau khi chuỗi xử lý Python đạt độ ổn định trên dữ liệu thật, toàn bộ thuật toán được chuyển sang **C++17** chạy trên **DSP worker thread riêng** (tiêu thụ mẫu PCM thô từ `SpscRingBuffer` do Oboe callback đẩy sang), tách biệt hoàn toàn khỏi luồng Vision+IMU và luồng SWF Backend. Kiến trúc thực thi thời gian thực phải đảm bảo các yêu cầu kỹ thuật sau:

1. **Tối ưu phép biến đổi FFT trên ARM bằng PFFFT (chốt duy nhất, không dùng FFTW):** Thay thế các phép tương quan chéo miền thời gian và lọc IIR hai chiều bằng phép xử lý miền tần số thống nhất sử dụng thư viện **PFFFT** (giấy phép BSD-like, tối ưu sẵn **ARM NEON**, đóng gói trực tiếp vào `native-core/` — không dùng FFTW do vướng giấy phép GPLv2+). Kích thước biến đổi bắt buộc đủ lớn cho chirp `40 ms` (`1920` mẫu) và chu kỳ `160 ms` (`7680` mẫu) mà không bị chồng lấp vòng (circular aliasing): chọn **`N_fft = 8192`** (xử lý từng nửa chu kỳ Up/Down hoặc overlap-save) hoặc **`N_fft = 16384`** (xử lý trọn chu kỳ `7680 + 1920 - 1 = 9599` mẫu). Với độ phức tạp $O(N \log N)$, toàn bộ khối Band-pass, Matched Filter, Hilbert Envelope và OS-CFAR trên DSP worker thread hoàn tất nhanh hơn rất nhiều so với chu kỳ `160 ms` (`dropped_samples = 0`, `xruns = 0`).
2. **Bảo đảm thời gian thực & ranh giới callback:** Oboe `onAudioReady` callback **chỉ** sao chép mẫu PCM TX/RX qua `SpscRingBuffer` (**zero DSP, zero alloc, zero lock, zero logging/I/O**). Toàn bộ bộ đệm `PFFFT`, bảng cửa sổ Hann, phổ xung mẫu tính sẵn và bộ nhớ làm việc của OS-CFAR / Complex OMP trên DSP worker thread phải được cấp phát sẵn khi khởi tạo phiên đo.
3. **Giao tiếp bất đồng bộ qua Ring Queue:** Đầu ra của DSP worker thread là cấu trúc gói gọn chứa tối đa $J_{\max} = 8$ ứng viên đã ghép cặp $\{(\hat{\tau}_{k,j}, \mathrm{PSR}_{k,j})\}$, vận tốc hướng tâm $\hat{v}_r$, cờ `is_unclipped` / $I_{\text{clip}}$ và dấu thời gian phần cứng **`CLOCK_BOOTTIME`** được đẩy vào hàng đợi khóa vòng (ring queue) để Module C tiêu thụ theo nhịp thực tế **`6,25 Hz`** (sliding-window thích nghi $M \in \{1, 3, 5\}$ với $T_{\text{PRI}} = 160\text{ ms}$).
4. **Kiểm định chéo Golden Vector:** Đầu ra của cài đặt C++17 trên cùng một đoạn tín hiệu WAV đầu vào phải khớp với đầu ra tham chiếu của bản Python trong sai số dấu phẩy động cho phép thông qua bộ kiểm thử GTest (kèm kiểm tra bộ nhớ ASan/UBSan).

---

## 6. Tiêu chí Nghiệm thu Định lượng và Miền Biên Thất bại

Module A được coi là hoàn thành và sẵn sàng bàn giao cho phép hợp nhất ở Module C khi vượt qua toàn bộ bộ chỉ số định lượng dưới đây trên cả tập kiểm thử tĩnh lẫn di động (sử dụng thước laser sai số $\le 1\text{ mm}$ làm chuẩn đối chiếu).

| Nhóm chỉ số | Mục tiêu nghiệm thu | Ghi chú điều kiện |
| :--- | :--- | :--- |
| **Độ chính xác cự ly tĩnh ($0{,}4\text{–}4{,}0\text{ m}$)** | Sai số bám sát mức `+1–4 cm` (đã đạt trên `out3_in19` từ `0,5–2,5 m`), tiến tới mức dưới `1–2 cm` khi hiệu chuẩn đầy đủ nhiệt độ và $d_{sm}$. | Áp dụng cho tường phẳng phản xạ tốt ở góc tới $\theta \in [0^\circ, 30^\circ]$; sử dụng hằng số nhiệt độ $c(T)$ để tránh trôi hệ thống tới ~`3%` khi chênh lệch nhiệt độ phòng (`18°C` vs `35°C`). |
| **Độ ổn định luồng & Khớp C++/Python** | `dropped_samples = 0`, `xruns_in/out = 0/0`, bộ unit test Python và GTest ASan/UBSan + Golden Vector đạt `100%` PASS. | Không xảy ra nghẽn khung hình hoặc rớt gói trên thiết bị thử nghiệm phổ thông (`realme RMX3461` và tối thiểu 2–3 dòng máy khác phân khúc). |
| **Khả năng tách đa đường & Chống nhiễu** | Duy trì phát hiện đúng đỉnh tường trong phòng có tiếng nói (`60–65 dBA`), tiếng quạt (`65–70 dBA`), và tự động kích hoạt cờ `clipping` khi bão hòa ADC. | Khi $\chi_{\text{out}}$ tụt xuống dưới ngưỡng Ziv–Zakai (~`15–16 dB`), sai số ước lượng độ trễ đơn kênh tăng vọt khỏi đường CRLB và phải dựa vào PSR thấp để báo cho Module C. |

Cuối cùng, kiến trúc triển khai Module A phải nhận diện rõ **bốn miền biên thất bại vật lý** mà kênh sóng âm đơn thuần không thể tự khắc phục: bề mặt tường hút âm mạnh (rèm vải dày, xốp tiêu âm) làm suy hao hoàn toàn sóng phản xạ; tạp âm môi trường vượt ngưỡng đẩy màng micro vào trạng thái bão hòa phi tuyến (`clipping`); góc tới quá xiên ($\theta > 45^\circ$) khiến sóng phản xạ gương dội lệch khỏi micro; và phần cứng thiết bị khóa cứng bộ lọc thông thấp cắt bỏ dải tần trên `16 kHz`. Trong các kịch bản biên này, nhiệm vụ của Module A là phát hiện trung thực sự suy giảm thông qua `clipping` hoặc chỉ số `PSR` thấp thay vì xuất ra giá trị khoảng cách giả, đảm bảo sự chuyển giao mượt mà cho nhánh thị giác – quán tính ở tầng hợp nhất phía sau.
