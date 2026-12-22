# Báo cáo & Quy trình Kiểm định Phần cứng với OboeTester (Module D — Sản phẩm 1)

Mục tiêu: xác nhận độ trễ vòng lặp âm thanh (round-trip latency), tính ổn định (glitches/xruns), hỗ trợ `InputPreset::Unprocessed`, và cấu hình tối ưu của chiếc điện thoại Android thử nghiệm **trước** khi thu dữ liệu đo khoảng cách tường.

## 1. Cài đặt OboeTester trên điện thoại thật
- Tải APK chính thức **OboeTester** từ trang Releases của `google/oboe` (hoặc build từ thư mục lưu trữ `/home/khanh/projects/dista-archive/oboe/apps/OboeTester`).
- Kết nối điện thoại qua USB, bật *USB Debugging*, kiểm tra bằng:
  ```bash
  adb devices -l
  adb install -r OboeTester.apk
  ```

## 2. Các bài kiểm tra bắt buộc trong OboeTester
1. **Device Info / Capabilities:**
   - Kiểm tra `PROPERTY_SUPPORT_AUDIO_SOURCE_UNPROCESSED` (có/không).
   - Kiểm tra native sample rate (ưu tiên `48000 Hz`) và `framesPerBurst` (ví dụ `96`, `192`, `256`).
2. **Round-Trip Latency Test (trong phòng yên tĩnh, bật loa ngoài ở mức âm lượng vừa):**
   - Đặt `API = AAudio`, `Sample Rate = 48000 Hz`, `Input Preset = Unprocessed`, `Perf Mode = Low Latency`, `Sharing Mode = Exclusive` (thử thêm `Shared` nếu `Exclusive` bị từ chối).
   - Chạy tối thiểu **5 lần** lặp lại; ghi nhận: latency trung vị (ms), confidence (%), độ lệch chuẩn.
3. **Glitch Test (Full-Duplex, chạy liên tục 60 giây):**
   - Chạy ở chế độ song công (`IN` + `OUT` cùng lúc) `48000 Hz`, `Unprocessed`, `Low Latency`.
   - Ghi nhận: `Glitch Count`, `XRun Count` (in/out), `Buffer Size (bursts)`.
4. **Speaker / Mic Route Sweep:**
   - Lặp lại phép kiểm tra với loa đáy vs loa thoại trên (nếu máy có loa kép) và từng micro có sẵn (bottom mic vs top/back mic) để chọn cặp phát–thu cho phản xạ tường rõ nhất.

## 3. Bảng kết quả kiểm định (điền sau khi đo trên máy thật)

| Hạng mục | Giá trị đo được | Ghi chú |
|---|---|---|
| Commit SHA / Phiên bản OboeTester | `BLOCKED (chưa kết nối máy thật)` | |
| Model / SoC / Android OS & API / ABI | | |
| `SUPPORT_AUDIO_SOURCE_UNPROCESSED` | | `true` / `false` |
| Backend thực tế & Sharing Mode | | `AAudio` + `Exclusive` / `Shared` |
| Sample Rate / Frames per Burst | | |
| Round-trip Latency (5 lần: min / median / max) | | ms + confidence % |
| Glitch Count / XRun Count (60s Full-Duplex) | | mục tiêu: `0` |
| Cặp Loa – Micro khuyến nghị | | |

## 4. Liên kết với bước tiếp theo
- Sau khi hoàn tất bảng trên, mở **Dista Logger APK**, chuyển sang chế độ **Profiling (15–22 kHz Sweep)** để ghi WAV trên đúng cặp loa–micro đã chọn, kéo file về máy và chạy:
  ```bash
  PYTHONPATH=research/src python3 -m dista_research.profiling data/recordings/<profiling.wav>
  ```
- Xác nhận dải băng thông tối ưu `[f0, f0 + B]` không bị suy hao/cắt cứng ở 16–20 kHz, sau đó chuyển sang chế độ **Sonar (Up–Down LFM Chirp)** ghi 4 mốc `0.5 m, 1 m, 2 m, 3 m` và chạy:
  ```bash
  PYTHONPATH=research/src python3 -m dista_research.sonar_verify data/recordings/<wall_1m.wav> \
    --f0-hz <f0> --bandwidth-hz <B>
  ```
