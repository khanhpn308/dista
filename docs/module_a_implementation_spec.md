# Đặc tả Kỹ thuật Triển khai Module A — Xử lý Tín hiệu Sonar Chủ động (Active Sonar DSP)

Tài liệu này xác lập đặc tả kỹ thuật đầy đủ cho việc thiết kế, kiểm chứng và đóng gói **Module A (Active Sonar DSP)** trong hệ thống đo khoảng cách bề mặt đa cảm biến trên thiết bị Android. Kế thừa trực tiếp luồng dữ liệu âm thanh thô sạch từ Module D (Google Oboe / AAudio), Module A đảm nhiệm vai trò biến cặp loa và micro phổ thông thành cảm biến đo khoảng cách vật lý tuyệt đối theo đơn vị mét, hoạt động độc lập ngay cả trước các bề mặt tường trắng trơn hoặc trong điều kiện thiếu sáng hoàn toàn.

---

## 1. Phạm vi Chức năng và Hợp đồng Dữ liệu Liên Module

Trong kiến trúc bốn khối của hệ thống, Module A nằm giữa tầng giao tiếp phần cứng (Module D) và bộ giải tối ưu hợp nhất phi tuyến trên cửa sổ trượt (Module C — SWF Backend). Khác với kênh thị giác – quán tính (Module B) vốn chỉ cung cấp chuyển động tương đối và dễ suy biến khi thiếu vân ảnh, Module A đóng vai trò mỏ neo tỉ lệ mét tuyệt đối giúp chặn sai số trôi tích lũy của IMU. Để các module có thể phát triển và kiểm thử độc lập, ranh giới dữ liệu vào và ra của Module A được khóa chặt theo hợp đồng giao diện dưới đây.

| Thành phần giao tiếp | Nguồn / Đích | Định dạng & Thông số kỹ thuật | Yêu cầu đồng bộ & Chất lượng |
| :--- | :--- | :--- | :--- |
| **Đầu vào âm thanh thô** | Từ Module D (`Oboe / AAudio`) | Luồng `PCM` đơn kênh (mono), tần số lấy mẫu $f_s = 48000\text{ Hz}$, chế độ `InputPreset::Unprocessed`. | Không rớt mẫu (`dropped_samples = 0`), không `xruns`, gắn nhãn thời gian phần cứng (`CLOCK_MONOTONIC` hoặc `CLOCK_BOOTTIME`). |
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
| **Số xung gộp trung vị ($M$)** | $5$ cặp xung | $M \in \{3, 5, 8\}$ | Gộp trung vị đường bao tương quan giúp triệt tiêu tạp âm xung đột ngột và tăng độ lợi thêm khoảng `5–7 dB`. |

---

## 3. Kiến trúc Chuỗi Xử lý Tín hiệu Số (DSP Pipeline)

Toàn bộ quá trình biến đổi từ mảng mẫu `PCM 48 kHz` sang tập ứng viên độ trễ sạch được tổ chức thành bảy bước nối tiếp. Cấu trúc này tách biệt rạch ròi giữa khâu lọc nhiễu băng thông hẹp, khâu nén xung tạo đỉnh, khâu hiệu chuẩn trễ hệ điều hành và khâu tách đỉnh đa đường.

1. **Lọc thông dải đầu vào (Band-pass Filtering):** Đưa tín hiệu thu $y[n]$ qua bộ lọc số Butterworth bậc 4–6 (hoặc bộ lọc FIR) giữ lại đúng dải tần $[f_0, f_0 + B]$ (`16–20 kHz`). Bước này loại bỏ hầu hết năng lượng tiếng nói, tiếng quạt và tạp âm giao thông trước khi thực hiện tương quan chéo.
2. **Kiểm tra bão hòa ADC (Clipping Gate):** Quét biên độ cực đại trên khung mẫu thô trước lọc để tính cờ `is_unclipped` ($I_{\text{valid}} = \mathbb{I}(\max_n |y[n]| < 0{,}95\,A_{\max})$, hoặc tương đương cờ lỗi $I_{\text{clip}} = \mathbb{I}(\max_n |y[n]| \ge 0{,}95\,A_{\max})$). Nếu xảy ra bão hòa (`is_unclipped = 0` / $I_{\text{clip}} = 1$, do gió thổi trực tiếp vào micro hoặc tiếng động cực lớn tạo sóng hài giả tràn vào dải siêu âm), khung dữ liệu bị loại bỏ ngay lập tức.
3. **Nén xung song song (Matched Filter / GCC):** Tính phép tương quan chéo giữa tín hiệu đã lọc với hai xung mẫu Up-Chirp và Down-Chirp thông qua biến đổi FFT và trích xuất đường bao giải tích (Hilbert envelope) $E[n] = |y_{\text{mf}}[n]|$. Trong kịch bản môi trường có tỷ số tín hiệu trên nhiễu (SNR) thấp, hệ thống hỗ trợ chuyển đổi sang phương pháp tương quan chéo tổng quát (GCC-PHAT, Eckart hoặc Hannan-Thomson) để làm trắng phổ pha và giữ đỉnh trễ ổn định.
4. **Gộp trung vị đa xung (Multi-Chirp Median Stacking):** Trên chu kỳ lặp $160\text{ ms}$, tính trung vị theo từng ô khoảng cách (range bin) qua $M$ cặp xung liên tiếp. Phép lấy trung vị giúp giữ nguyên đỉnh phản xạ của bức tường (vốn xuất hiện ổn định ở mọi xung) trong khi loại bỏ hoàn toàn các đỉnh giả do tạp âm xung tức thời (tiếng vỗ tay, tiếng va chạm kim loại chỉ xuất hiện ở 1–2 xung lẻ).
5. **Khử trễ Android bằng đường truyền trực tiếp (Direct-Path Calibration):** Theo nguyên lý tự thu (*BeepBeep*), đỉnh đầu tiên có năng lượng vượt trội $\tau_{\text{dp}}$ luôn ứng với sóng truyền thẳng từ loa qua vỏ máy tới micro trên quãng đường cố định $d_{sm}$, qua đó hấp thụ toàn bộ độ trễ bộ đệm ngẫu nhiên của hệ điều hành Android. Hệ thống lấy $\tau_{\text{dp}}$ làm mốc $t = 0$ và cắt bỏ vùng cửa sổ ngay sau $\tau_{\text{dp}}$ (tăng tham số `direct_path_exclusion_s` từ `0,9 ms` lên `1,5 ms` để loại triệt để đuôi ring-down quanh `0,227–0,230 m` đã quan sát thấy trên thực nghiệm).
6. **Phát hiện đỉnh thích nghi OS-CFAR và Đánh giá chất lượng PSR:** Áp dụng bộ phát hiện ngưỡng thích nghi phi tham số theo thống kê thứ tự (**OS-CFAR**) trên đường bao tương quan chéo sau vùng loại trừ Direct Path. Bằng cách sắp xếp biên độ của $N$ ô tham chiếu lân cận và chọn giá trị xếp hạng thứ $k$ làm mức nền ước lượng, OS-CFAR bỏ qua được tối đa $N - k$ đỉnh nhiễu mạnh kế bên để tránh hiện tượng che khuất mục tiêu yếu hơn (*Target Masking*). Mỗi đỉnh trong tập ứng viên $\{\hat{\tau}_{k,j}\}$ được gán chỉ số tỷ số đỉnh trên búp phụ (**PSR**):

$$\mathrm{PSR}_{k,j} = \frac{P(\tau_{k,j}) - \mu_{\text{side}}}{\sigma_{\text{side}}}$$

7. **Nội suy cận mẫu và Triệt tiêu ghép cặp Range–Doppler:** Tại tần số $48\text{ kHz}$, khoảng cách giữa hai mẫu liên tiếp tương ứng bước lượng tử hóa $\Delta d_s = \frac{c}{2 f_s} \approx 3{,}57\text{ mm}$ (tại $c = 343\text{ m/s}$). Để khắc phục tổn thất lệch mẫu (*Straddle Loss*) và đạt độ phân giải đọc đỉnh dưới `1 mm`, hệ thống khớp parabol qua ba điểm quanh chỉ số cực đại $n^*$:

$$\hat{n} = n^* + \frac{E[n^*-1] - E[n^*+1]}{2\big(E[n^*-1] - 2E[n^*] + E[n^*+1]\big)}, \qquad \hat{\tau} = \frac{\hat{n}}{f_s}$$

Sau khi ghép cặp đỉnh của nhánh Up-Chirp ($\tau_k^+$) và Down-Chirp ($\tau_k^-$), thời gian bay hiệu dụng $\tau_{\text{echo},k}$ được tính bằng công thức trung bình:

$$\tau_{\text{echo},k} = \frac{\tau_k^+ + \tau_k^-}{2} - \tau_{\text{dp}} + \frac{d_{sm}}{c}$$

Khi thiết bị di chuyển với vận tốc hướng tâm $v_r = -\mathbf{n}^\top \mathbf{v}_k$, sai số dịch đỉnh trên hai xung mang dấu đối lập $\Delta \tau_D^\pm \approx \mp \frac{f_c}{\mu} \frac{2 v_r}{c}$ (với $f_c = f_0 + B/2$). Do đó, phép lấy trung bình triệt tiêu sai số Doppler bậc nhất, đồng thời hiệu số $\tau_k^- - \tau_k^+$ cung cấp thêm ước lượng kiểm chứng vận tốc hướng tâm $v_r$.

---

## 4. Chiến lược Xử lý Đa đường, Che lấp và Giới hạn Vật lý

Kết quả thực nghiệm từ Module D và phân tích ngân sách liên kết âm học chỉ ra hai thách thức cốt lõi khi đưa bộ lọc ra môi trường phòng thực tế: hiện tượng che lấp bởi tia rò trực tiếp và sự xuất hiện của các đỉnh phản xạ ký sinh (clutter) từ bàn ghế hoặc vật cản xung quanh. Về mặt ngân sách năng lượng, một máy Android phổ thông phát ở dải `16–20 kHz` đạt tầm giới hạn thuần năng lượng khoảng `10,3 m` (đơn xung) và `13,5 m` (khi gộp $M = 5$ xung), nhưng tầm đo ổn định thực tế chỉ rơi vào khoảng `3,5–6 m` do bị chi phối bởi đa đường và che lấp Direct Path. Thiết kế của Module A xử lý các hiện tượng này dựa trên bốn cơ chế phòng vệ định lượng.

Thứ nhất, trong kịch bản minh họa ngân sách liên kết (giả định $d_{sm} = 0{,}12\text{ m}$ — với `realme RMX3461` giá trị cấu hình thực tế là $d_{sm} = 0{,}14\text{ m}$), suy hao không khí $\alpha_{\text{air}} = 0{,}4\text{ dB/m}$, suy hao phản xạ tường $L_\Gamma = 1{,}5\text{ dB}$ và suy hao định hướng loa đáy $L_{\text{dir}} = 6\text{ dB}$, tín hiệu rò trực tiếp mạnh hơn tín hiệu dội từ bức tường phẳng tới `32,7 dB` ở cự ly `1,0 m`, `43,9 dB` ở `3,0 m` và lên tới `54,4 dB` ở `7,0 m`. Vì vậy, cửa sổ cắt `direct_path_exclusion_s = 1,5 ms` là điều kiện bắt buộc để búp phụ và đuôi dao động của tia rò trực tiếp không tạo báo giả như trường hợp sai số `-77 cm` và `-127 cm` từng ghi nhận trên tuyến `out_id = 2, in_id = 21`.

Thứ hai, trong báo cáo Module D, kiểm tra tự động `sonar_verify` (không truyền Ground Truth) mới đạt `1/5` trên tuyến `out_id = 3, in_id = 19` do xuất hiện một đỉnh phản xạ phụ cố định ở vùng `0,75–0,96 m` (mức `-16` đến `-23 dB` so với Direct Path) lấn át đỉnh tường thật khi tường ở cự ly `1,5–2,5 m` (nơi tỷ số `peak / median` giảm xuống `1,4–4,4×`; lưu ý phân biệt chỉ số `peak / median` này với z-score $\mathrm{PSR} = (P - \mu_{\text{side}})/\sigma_{\text{side}}$ dùng cho ngưỡng `min_wall_psr = 5,0` trong `sonar_verify.py`). Việc sử dụng **OS-CFAR** thay cho CA-CFAR truyền thống giúp ngưỡng nhiễu cục bộ không bị kéo vọt lên khi có một đỉnh đa đường mạnh nằm sát bên, bảo toàn được tập ứng viên tường thật để chuyển sang tầng lọc dẫn đường bằng chuyển động (Motion-Guided Gating) ở Module C. Đồng thời, nếu PSR tụt xuống dưới ngưỡng an toàn (ví dụ dưới `8 dB`), hệ thống tăng phương sai nhiễu $R_{\text{sonar}}$ lên cực đại để nhường quyền dẫn đường cho kênh hình ảnh.

Thứ ba, khi độ rộng nửa cực đại của búp chính quanh cổng tìm kiếm bị giãn bất thường ($\mathrm{FWHM} > 1{,}3\,\mathrm{FWHM}_0$), tín hiệu đang chịu hiện tượng hai tia phản xạ chồng lấp dưới giới hạn phân giải Rayleigh ($\Delta R \approx 4{,}29\text{ cm}$). Lúc này, Module A kích hoạt nhánh khôi phục thưa $L_1$ bằng cách dựng từ điển mẫu xung dịch trễ trên lưới mịn $\mathbf{\Phi} = [\mathbf{s}(\tau_1), \dots, \mathbf{s}(\tau_G)]$ ($G \approx 50\text{–}100$ điểm trong đoạn cửa sổ cổng $\mathbf{y}_{\text{gate}}$) và giải bài toán tối ưu bằng thuật toán **Orthogonal Matching Pursuit (OMP)** dừng sớm tại tối đa $S = 3$ tia:

$$\hat{\boldsymbol{\alpha}} = \arg\min_{\boldsymbol{\alpha}} \frac{1}{2}\|\mathbf{y}_{\text{gate}} - \mathbf{\Phi}\boldsymbol{\alpha}\|_2^2 + \lambda_1 \|\boldsymbol{\alpha}\|_1$$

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

1. **Tối ưu phép biến đổi FFT trên ARM:** Thay thế các phép tương quan chéo miền thời gian bằng nhân phức trong miền tần số sử dụng thư viện **PFFFT** hoặc **FFTW** có bật tối ưu tập lệnh **ARM NEON**. Với kích thước khung xử lý $N \approx 2048\text{–}4096$ mẫu ở $48\text{ kHz}$, độ phức tạp tiệm cận $O(N \log N)$ giữ tổng thời gian tính toán của khối Band-pass, Matched Filter và OS-CFAR trên DSP worker thread ở mức rất thấp để không gây tràn hàng đợi vòng (`dropped_samples = 0`, `xruns = 0`).
2. **Bảo đảm thời gian thực & ranh giới callback:** Oboe `onAudioReady` callback **chỉ** sao chép mẫu PCM TX/RX qua `SpscRingBuffer` (**zero DSP, zero alloc, zero lock, zero logging/I/O**). Toàn bộ bộ đệm FFT, mảng lọc IIR/FIR, bảng cửa sổ Hann và bộ nhớ làm việc của OS-CFAR / OMP trên DSP worker thread cũng phải được cấp phát sẵn khi khởi tạo phiên đo.
3. **Giao tiếp bất đồng bộ qua Ring Queue:** Đầu ra của DSP worker thread là cấu trúc gói gọn chứa $(\hat{\tau}_{k,j}, \mathrm{PSR}_{k,j})$, vận tốc hướng tâm $v_r$, cờ `is_unclipped` / $I_{\text{clip}}$ và dấu thời gian phần cứng được đẩy vào hàng đợi khóa vòng (ring queue) để Module C tiêu thụ theo nhịp thực tế **`6,25 Hz`** (sliding-window median $M = 5$ với $T_{\text{PRI}} = 160\text{ ms}$; hoặc `1,25 Hz` nếu không chồng lấn).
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
