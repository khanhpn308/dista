# Báo cáo Tổng kết & Nghiệm thu Module D — Dista Sonar Logger

- **Ngày xuất báo cáo:** 2026-12-24
- **Repository / Branch:** `khanhpn308/dista` — `feat/module-d-sonar-logger` (base `main` `399af6e`)
- **Commit code đã cập nhật (local):** `64021a2` (`chore(module-d): update default chirp timing to 40ms/40ms/160ms matching latest APK`)
- **Commit gần nhất đã pass full CI (theo `CHECKPOINT.md`):** `242c5eb`
- **Thiết bị thử nghiệm:** `realme RMX3461` | Android 11 (`SDK 30`) | `arm64-v8a`
- **Kết luận tổng thể:** **GẦN HOÀN TẤT (~85–90%) — Đạt kỹ thuật cốt lõi (audio/camera/IMU sync + chọn route + đo khoảng cách chính xác `+1–4 cm`); còn thiếu bảng OboeTester, lượt Doppler (và `3.0 m` nếu cần), push commit `64021a2` và chạy lại full CI trên máy có Android SDK/NDK để đóng PR.**

---

## 1. Trạng thái Code & Kiểm thử (Software Gates)

| Hạng mục | Trạng thái | Ghi chú |
|---|---|---|
| **Python (`research/`)** | **PASS (updated `64021a2`)** | Cập nhật mặc định `chirp_duration_s = 0.040`, `inter_chirp_gap_s = 0.040`, `expected_period_s = 0.160`; `pytest` đạt **21/21 passed**. |
| **Native C++17 (`native-core/`)** | **Cập nhật header (`64021a2`)** | Đã cập nhật `chirp_generator.hpp` (`0.040 / 0.040`). Trên `242c5eb`: **8/8** GTest ASan/UBSan + **1/1** golden vector + `clang-format`/`clang-tidy` PASS. Cần chạy lại trên máy có toolchain C++. |
| **Android Logger APK (`android/`)** | **Verified APK (`app-debug (1).apk`)** | Đã xác nhận `DEFAULT_CHIRP_DURATION_S = 0.04`, `DEFAULT_INTER_CHIRP_GAP_S = 0.04`, `DEFAULT_PERIOD_S = 0.16` trong DEX và đồng bộ lại vào `SessionModels.kt`, `SessionModelsTest.kt`, `oboe_sonar_logger.hpp` (`period_samples_ = 7680U`). Trên `242c5eb`: build, lint, detekt, ktlint, **6/6** JVM test, 16 KB ELF, security đều PASS. |

### Đối chiếu cấu hình trong `app-debug (1).apk` vs `session_meta.json` thực tế
- `sample_rate_hz`: `48000 Hz` (`AAudio`, `InputPreset::Unprocessed`, mono in/out)
- `f0_hz` / `bandwidth_hz`: `16000.0 Hz` / `4000.0 Hz` (dải `16–20 kHz`, cửa sổ Hann)
- `chirp_duration_s`: `0.040 s` (`40 ms`) — tăng từ `0.005 s`
- `inter_chirp_gap_s`: `0.040 s` (`40 ms`) — tăng từ `0.025 s`
- `period_s`: `0.160 s` (`160 ms`) — tăng từ `0.060 s`
- `amplitude`: `0.8`
- `sweep`: `15000–22000 Hz`, `sweep_duration_s = 0.100 s`

---

## 2. Sức khỏe Hệ thống & Đồng bộ Đa cảm biến (10/10 sessions)

Kiểm tra trên toàn bộ **10 session** trong `outid=3-inid=19.zip` và `outid=2-inid=21.zip`:

| Stream | Kết quả đo được | Trạng thái |
|---|---|---|
| **Audio (`AAudio`, `Unprocessed`)** | `dropped_samples = 0`, `xruns_in/out = 0/0`, `clipped = false` (10/10) | **PASS** |
| **Biên độ thu (`max_abs_amplitude`)** | `0.013–0.019` (riêng `out3_in19 1.5 m` = `0.085`, ~`-36 dBFS`) | **PASS (hơi nhỏ, còn nhiều headroom)** |
| **Camera2 (`640×480`)** | `28.7–29.8 Hz`, `t_boottime_ns` đơn điệu tăng (`mono = True`) (10/10) | **PASS** |
| **IMU (`acc` + `gyro`)** | `acc: 250 Hz`, `gyro: 250 Hz`, đơn điệu tăng (`mono = True`) (10/10) | **PASS** |
| **Capability / Negotiation** | `exclusive_input = true`, `exclusive_output = false`, `input_burst = 96`, `output_burst = 192` | **OK** |

---

## 3. So sánh Hiệu năng Sonar: `out_id=3, in_id=19` vs `out_id=2, in_id=21`

Điều kiện xử lý: `dista_research` (`bandpass_filter` 16–20 kHz bậc 4 → matched filter `Hilbert` Up/Down Hann `40 ms` → `_median_stack_envelope` theo chu kỳ `160 ms`), `c = 346.45 m/s` (`25 °C`), `baseline = 0.14 m`.

### 3.1. Kết quả đỉnh phản xạ quanh Ground Truth (`±0.15 m`)

| GT (m) | `out3_in19` Up / Down | `out3_in19` Mức (dB rel DP) | `out3_in19` PSR | `out2_in21` Up / Down | `out2_in21` Mức (dB rel DP) |
|---:|---|---|---:|---|---:|
| **0.5 m** | **0.53 m / 0.54 m** | `-15.6 dB` | **12.0× / 11.9×** | `0.62 m / 0.41 m` | `-29.8 dB` |
| **1.0 m** | **1.03 m / 1.03 m** | `-19.4 dB` | **6.3× / 6.4×** | `0.93 m / 0.94 m` | `-38.4 dB` |
| **1.5 m** | **1.51 m / 1.52 m** | `-24.1 dB` | **3.8× / 4.4×** | `1.59 m / 1.59 m` | `-44.2 dB` |
| **2.0 m** | **2.01 m / 2.01 m** | `-29.1 dB` | **2.3× / 2.4×** | `1.85 m / 1.85 m` | `-41.6 dB` |
| **2.5 m** | **2.51 m / 2.51 m** | `-29.5 dB` | **1.9× / 1.4×** | `2.37 m / 2.36 m` | `-50.2 dB` |

### 3.2. Kết quả `sonar_verify` tự động (không truyền GT)
- **`out3_in19`:** **1/5 PASS** (`1.0 m` → **`1.031 m`**, sai số **`+3.07 cm`**, `vel = +0.005 m/s`). Các mốc `0.5, 1.5, 2.0, 2.5 m` fail tự động vì:
  - Phản xạ phụ cố định ở vùng **`0.75–0.96 m`** (`-16` đến `-23 dB` rel DP) cao hơn đỉnh tường thật khi tường ở xa.
  - Từ `1.5–2.5 m`, đỉnh tường vẫn bám sát GT (`+1–2 cm`) nhưng PSR giảm xuống dưới ngưỡng `5.0` do biên độ thu nhỏ.
- **`out2_in21`:** **2/5 PASS** nhưng đều là **false positive** do bắt nhầm đuôi Direct Path / ring-down quanh `0.227–0.230 m` (ở mốc `1.0 m` → `0.230 m`, sai `-77 cm`; mốc `1.5 m` → `0.227 m`, sai `-127 cm`).

### 3.3. Biểu đồ Echo Profile so sánh 2 route

Biểu đồ chi tiết: `echo_profiles_comparison.png`.

**Quyết định phần cứng cho `realme RMX3461`:** Chốt route **`out_id = 3, in_id = 19`**. Route này cho mức phản xạ tường mạnh hơn **`14–21 dB`** ở mọi khoảng cách, đường cong Up/Down trùng khít, và bám đúng vị trí tường từ `0.5 m` đến `2.5 m` với sai số chỉ **`+1 đến +4 cm`**.

---

## 4. Khuyến nghị Kỹ thuật trước khi sang Stage 1

1. **Tăng `direct_path_exclusion_s`** từ `0.9 ms` lên khoảng `1.5 ms` (nếu không cần đo gần dưới `0.35 m`) để tránh bắt nhầm đuôi DP / ring-down quanh `0.23 m`.
2. **Tăng nhẹ âm lượng loa media** khi thu dataset chính thức (hiện `max_abs_amplitude ≈ 0.015`, còn dư rất nhiều headroom so với clipping threshold `0.95`).
3. **Đo lại ở môi trường thoáng hơn quanh `0.75–0.96 m`** (loại bỏ bàn/vật cản cố định hoặc đổi góc cầm máy) nếu muốn `sonar_verify` tự động PASS ở cả `1.5–2.5 m` mà không cần hạ ngưỡng `min_wall_psr`.

---

## 5. Checklist Các Mục Còn Mở Để Đóng PR Module D

- [x] Cập nhật code Python/C++/Android khớp APK mới (`0.040 / 0.040 / 0.160`) — commit local `64021a2`
- [x] Python unit tests (`21/21` pytest PASS)
- [x] Thu & phân tích 5 mốc ground-truth `0.5–2.5 m` trên cả 2 route, chốt `out_id=3, in_id=19`
- [x] Xác nhận `0` drop, `0` xruns, `0` clip, Camera `~29.5 Hz` & IMU `250 Hz` đơn điệu `CLOCK_BOOTTIME`
- [ ] **Push commit `64021a2` lên GitHub** (đang bị chặn HTTP 403 do quyền token trong môi trường Colab)
- [ ] **Hoàn thiện bảng OboeTester** trong `docs/hardware/oboetester_protocol.md` §3 (Round-Trip Latency 5× + 60s Full-Duplex Glitch Test trên `out_id=3, in_id=19`)
- [ ] **Thu bổ sung** 1 lượt `3.0 m` (nếu bám sát protocol) + 1 lượt **Doppler di chuyển tay chậm** trên `out_id=3, in_id=19`
- [ ] Chạy `python3 harness/runner.py run ci` trên máy Linux có Android SDK/NDK, chạy `independent-audit`, mở PR `feat/module-d-sonar-logger` → `main`
