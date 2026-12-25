# Báo cáo Triển khai Module A — Active Sonar DSP (`@module_a_imple`)

- **Ngày cập nhật báo cáo:** 2026-12-24
- **Repository / Branch:** `khanhpn308/dista` — `feat/module-a-sonar-dsp` (tách từ `33ef19e`)
- **Commit SHA được audit (`PASS`):** `907adbf5a88bae640e506e24f915ba0eaa2fe8ae`
  - Chuỗi commit triển khai & khắc phục:
    - `6844f44`: Triển khai Python Stage 1 + pure C++17 Stage 2 (`marton78/pffft` pinned) + Golden Vectors
    - `41bcf20`: Báo cáo khởi tạo Module A
    - `e0f3de4`: Zero-alloc `OmpWorkspace`, `SonarStreamProcessor`, tích hợp Android NDK `SonarDspWorker`
    - `ad05955`: Khắc phục Independent Audit Cycle 1 (DP phase lock, sample-indexed `CLOCK_BOOTTIME`, `hop+1`, opt-in flag + teardown order)
    - `907adbf`: Khắc phục Independent Audit Cycle 2 (cổng SNR/PSR/consistency trong `AcquirePhaseAndDrain`, fix race `sample_rate_hz`, ghép cặp chính xác `(ts.position - drained_startup_frames, norm.boottime_ns)`, parity Python/C++ & bounds checks)
- **Tài liệu đặc tả đối chiếu:** [module_a_implementation_spec.md](module_a_implementation_spec.md), [dista_proposal.md](spec/dista_proposal.md) §1.2 & §1.9, [ADR-001](adr/ADR-001-architecture-and-clock-sync.md)
- **Toolchain kiểm định (`DOCTOR PASS`):**
  - Python `3.13.18` | NumPy `2.4.6` | SciPy `1.16.3` | `ruff 0.17.8` | `mypy 2.5.0` (strict) | `pytest 9.2.0`
  - C++17: `g++ 13.3.0` (Ubuntu 24.04) | CMake `3.31.10` | Ninja `1.11.1` | `clang-format 23.1.8` | `clang-tidy 23.1.8`
  - Android: JDK 21 (`21.0.13.1`) | Android SDK (`platforms;android-37.0`, `build-tools;36.0.0`, `ndk;29.0.14206865`, `cmake;3.31.6`) | Gradle Wrapper `9.6.0`
  - FFT vendor: `marton78/pffft` pinned SHA `c136dfb36314058c8e2fcbca5cd5a113b083ea26`
- **Trạng thái tổng thể:**
  - **Chặng 1 (Python `research/`):** **PASS** (`36/36` pytest, `mypy --strict`, `ruff`)
  - **Chặng 2 (Pure C++17 `native-core/` + PFFFT + zero-alloc `OmpWorkspace` + gated `SonarStreamProcessor`):** **PASS** (`18/18` GTest ASan+UBSan, `2/2` Golden Vectors, `clang-format` & `clang-tidy`)
  - **Tích hợp Android NDK (`android/` `SonarDspWorker`, `arm64-v8a` NEON, 16 KB ELF):** **PASS** (6/6 JVM unit tests, Android Lint, `detekt` + `ktlint`, `zipalign -P 16` + 4/4 `.so` 16 KB aligned, security)
  - **Independent Code & Math Audit (Cycle 3 trên `907adbf`):** **`PASS`** (`0` P0, `0` P1, `0` P2)
  - **Hạng mục phần cứng còn lại (ngoài code):** Thu thêm 1–2 session di chuyển tay thật (`0.1–0.5 m/s`) trên `out_id=3, in_id=19` để kiểm chứng Doppler thực địa.

---

## 1. Kiến trúc & Đối chiếu Spec-to-Code

| Khối / Yêu cầu Spec | File Python (`research/`) | File C++17 / Android | Chi tiết khóa toán học & thực thi |
|---|---|---|---|
| **Typed Config & Validation** | `src/dista_research/config.py` (`SonarDspConfig`) | `native-core/include/dista/dsp/sonar_dsp.hpp` | `48 kHz`, `16–20 kHz`, `40 ms / 40 ms / 160 ms`, `N_fft = 16384`, `d_sm = 0.14 m`, `c(25°C) = 346.45 m/s`, `direct_path_exclusion_s = 1.5 ms`, ràng buộc `omp_gate_half_samples <= (kMaxOmpGateLen - 1) / 2`. |
| **1. Raw Clipping Gate** | `sonar_dsp.py::check_raw_clipping` | `sonar_dsp.cpp::CheckRawClipping` | Chạy trước lọc; chặn mẫu `>= 0.95 * full_scale` (khớp IEEE-754 float32) và mọi giá trị `NaN`/`Inf`; xuất cờ `is_unclipped`. |
| **2. Unified FFT Bandpass + MF + Hilbert** | `sonar_dsp.py::FftMatchedFilter` | `sonar_dsp.cpp::FftMatchedFilter` (ẩn `<pffft/pffft.h>`) | Gộp chung `N_fft = 16384`; nhân phổ băng `[5462, 6826]`, nhân `2.0` tần số dương cho Hilbert analytic envelope; tùy chọn `use_gcc_phat`. |
| **3. Motion-Adaptive Median Stacking** | `sonar_dsp.py::AdaptiveMedianStacker` | `sonar_dsp.cpp::SonarDspPipeline` | Tĩnh (`|v_r| <= 0.05 m/s`) dùng `M = 5`; di chuyển (`|v_r| > 0.05 m/s`) hạ `M = 1`. Cả Python & C++ cùng cơ chế decay `_missed_motion_frames` 3 frame. |
| **4. DP Calibration & Exclusion** | `sonar_dsp.py::_slice_aligned` / `process_recording` | `sonar_dsp.cpp::ProcessFrame` + `SonarStreamProcessor` | Căn theo đỉnh DP bằng `circular_medoid` đa chu kỳ; `hop = fft_size - chirp_len + 1`; cắt bỏ `1.5 ms` sau DP (triệt báo giả `~0.23 m`). |
| **5. OS-CFAR + NMS + MAD-PSR** | `sonar_dsp.py::os_cfar_detect` | `sonar_dsp.cpp::OsCfarDetectInto` | `G = 32`, `N_ref = 256`, `k = floor(0.75 * N_ref) = 192`, **`cfar_alpha = 1.30`**, NMS `24` mẫu, `J_max = 8`, PSR median/MAD. |
| **6. Complex OMP (Sub-FWHM, Zero-Alloc)** | `sonar_dsp.py::complex_omp_resolve` | `sonar_dsp.cpp::ComplexOmpResolveInto` (`OmpWorkspace`) | Kích hoạt khi `FWHM > 1.3 * FWHM_0` (`31.09` mẫu ≈ `11.22 cm`); giải điều chế baseband + tinh chỉnh trực giao LS (RELAX/back-fit), `S_max = 3`, `omp_residual_tol = 0.05`. Toàn bộ bộ nhớ cấp phát sẵn trong `OmpWorkspace`; rollback `prev_selected` / `prev_sel_count` khi `solve_support()` thất bại. |
| **7. Doppler Pairing & TOA** | `sonar_dsp.py::pair_up_down_candidates` | `sonar_dsp.cpp::PairUpDownInto` | Cửa sổ `|Δτ - expected| <= 2.5 ms` (`|v_r| <= 1.2 m/s`), tỷ số biên độ `<= 3.0`, ghép tham lam 1–1; quy ước `v_r > 0` = mục tiêu tiến lại gần (`+n^T v_k`). |
| **8. Gated Streaming Processor** | `process_recording` | `sonar_dsp.cpp::SonarStreamProcessor` | Ctor chặn `period_samples_ <= kPreMarginSamples`; `AcquirePhaseAndDrain()` kiểm tra đỉnh năng lượng `>= 1e-4`, tỷ lệ peak/median 32-bin `>= 5.0`, `count_k >= 2`, đồng thuận vòng quanh medoid (`>= 2` & `>= 50%` trong `jitter_tol`), và khoảng cách `InterPairSamples()`. Test `StreamProcessorWaitsThroughStartupSilenceAndLocksOntoChirps` (4 chu kỳ im lặng + 9 chu kỳ chirp pha 5200). |
| **9. Android NDK Off-RT Worker** | — | `android/app/src/main/cpp/audio/sonar_dsp_worker.{hpp,cpp}`, `oboe_sonar_logger.{hpp,cpp}` | `arm64-v8a` NEON + 16 KB ELF. `onAudioReady` **giữ nguyên tuyệt đối** (zero DSP/alloc/lock/log/JNI). `LoggerConfig::enable_realtime_dsp = false` (opt-in Stage 4). `out_rate` & `drained_startup_frames` truyền theo giá trị vào `RunIoLoop`. Ghép cặp chính xác `(ts.position - drained_startup_frames, norm.boottime_ns)` theo gốc post-drain `rx_ring_` (`has_hw_anchor` hỗ trợ offset âm đầu phiên); trim timestamp khi ghi một phần trong `PushPcm()`; thứ tự dừng: `io_thread_.join()` → `CloseStreamsLocked()` → `dsp_worker_->Stop()`. |
| **CRLB / ZZB & Golden Vectors** | `src/dista_research/bounds.py`, `export_module_a_golden.py` | `native-core/tests/golden_tests.cpp` | `module_a_dsp_48k.json` (`188.7 KB`); kiểm tra `reference_fwhm_samples`, `env_up`/`env_down`, static clutter, Doppler `+0.40 m/s`, OMP `6.0 cm / 90°`, clipping gate. |

---

## 2. Kết quả Kiểm định Thực tế trên `realme RMX3461` (10 sessions)

Cấu hình chốt: `cfar_rank_ratio = 0.75`, **`cfar_alpha = 1.30`**, `direct_path_exclusion_s = 1.5 ms`, `N_fft = 16384`.

### 2.1. Tuyến đã chốt `out_id = 3, in_id = 19` (`outid=3-inid=19.zip`)

| GT (m) | Số frame | Hit% (`±6 cm`) | Báo giả `<0.28 m` | Rank (mid) | Ước lượng (m) | Sai số (cm) | PSR (mid) | Số ứng viên |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **0.5 m** | 41 | `63.4%` | **0** | 2 | **0.539 m** | `+3.89 cm` | `2.13` | 3 |
| **1.0 m** | 74 | **`98.6%`** | **0** | 2 | **1.034 m** | `+3.42 cm` | `3.26` | 6 |
| **1.5 m** | 51 | `78.4%` | **0** | **1** | **1.510 m** | `+1.00 cm` | **`4.92`** | 5 |
| **2.0 m** | 48 | **`97.9%`** | **0** | 3 | **2.007 m** | `+0.73 cm` | `2.27` | 7 |
| **2.5 m** | 46 | **`82.6%`** | **0** | 5 | **2.513 m** | `+1.33 cm` | `1.73` | 5 |

- Thu hồi **5/5 mốc** `0.5–2.5 m` ở frame giữa, sai số **`+0.73` đến `+3.89 cm`**, **`0/260` frame** báo giả `< 0.28 m`.

### 2.2. Tuyến đối chứng `out_id = 2, in_id = 21` (`outid=2-inid=21.zip`)

| GT (m) | Số frame | Hit% (`±6 cm`) | Báo giả `<0.28 m` | Kết quả mid frame | Số ứng viên |
|---:|---:|---:|---:|---|---:|
| **0.5 m** | 52 | `0.0%` | 0 | `MISS` | 6 |
| **1.0 m** | 51 | `2.0%` | 0 | `MISS` | 5 |
| **1.5 m** | 46 | `0.0%` | 0 | `MISS` | 4 |
| **2.0 m** | 52 | `0.0%` | 0 | `MISS` | 3 |
| **2.5 m** | 64 | `1.6%` | 0 | `MISS` | 3 |

- **`0/265` frame** báo giả `< 0.28 m`; xác nhận `out_id=3, in_id=19` vượt trội hoàn toàn (14–21 dB).

---

## 3. Kết quả Kiểm chứng Mô phỏng (Doppler, OMP, Stacking, CRLB/ZZB)

### 3.1. Triệt tiêu Doppler Up–Down (chính xác thời gian liên tục tại `1.5000 m`)

| $v_r$ thực (m/s) | Khoảng cách ước lượng (m) | Sai số cự ly (mm) | $\hat{v}_r$ (m/s) | Sai số vận tốc (mm/s) |
|---:|---:|---:|---:|---:|
| `-0.5` | `1.5000` | **`-0.01 mm`** | `-0.5011` | `-1.14 mm/s` |
| `0.0` | `1.5000` | **`+0.00 mm`** | `+0.0000` | `0.00 mm/s` |
| `+0.3` | `1.5000` | **`+0.00 mm`** | `+0.2993` | `-0.72 mm/s` |
| `+0.5` | `1.5000` | **`+0.00 mm`** | `+0.4982` | `-1.75 mm/s` |

### 3.2. Complex OMP tách 2 tia dưới `FWHM_0` (`sep = 6.0 cm < 11.22 cm`)

| Độ lệch pha sóng mang | Số tia tách | Sai số tia 1 (cm) | Sai số tia 2 (cm) |
|---:|---:|---:|---:|
| `0°` | `2` | `-0.07 cm` | `+0.07 cm` |
| `90°` | `2` | `+0.83 cm` | `+1.15 cm` |
| `135°` | `2` | `+0.11 cm` | `+0.07 cm` |

### 3.3. Monte-Carlo đối chiếu CRLB & ZZB (`seed = 42`, `n_trials = 100`/mức SNR)

| $\chi_{\text{out}}$ (dB) | RMSE (mm) | MAE (mm) | P95 (mm) | CRLB (mm) | ZZB (mm) | Tỷ lệ outlier |
|---:|---:|---:|---:|---:|---:|---:|
| `5 dB` | `452.61` | `362.64` | `790.33` | `13.43` | `209.93` | `0.76` |
| `10 dB` | `261.38` | `128.96` | `718.98` | `7.55` | `73.41` | `0.24` |
| `15 dB` | `9.59` | `7.63` | `18.53` | `4.25` | `5.71` | `0.00` |
| `16 dB` | `7.21` | `5.48` | `14.70` | `3.78` | `4.00` | `0.00` |
| `20 dB` | `5.27` | `4.12` | `9.97` | **`2.39`** | `2.39` | `0.00` |
| `25 dB` | `2.74` | `2.19` | `5.02` | `1.34` | `1.34` | `0.00` |

### 3.4. Motion-Adaptive Median Stacking & Clipping Gate
- Tĩnh (`v_r = 0`) kèm burst nhiễu `std = 0.12` ở chu kỳ 3: `stack_depth_used = 5`, triệt hoàn toàn outlier, sai số `< 1 cm`.
- Di chuyển (`v_r = 0.30 m/s`, `~9.6 cm/chu kỳ`): `stack_depth_used = 1`, bám sát vị trí cuối sai số `< 1.5 cm`.
- Clipping Gate: chặn đúng mẫu `0.95` (IEEE-754 float32) và `NaN`, trả về `is_unclipped = false` và `0` ứng viên.

---

## 4. Bằng chứng 13/13 Cổng Kiểm định Tự động (`harness/runner.py`)

> Lưu ý minh bạch theo `00-core-governance.md`: Cả **13/13 gate riêng lẻ đều `PASS`** (`0` fail, `0` error, `0` skipped) trên đúng diff 6 file đã commit tại `907adbf`. Trạng thái tổng thể trong từng `result.json` là `BLOCKED` chỉ vì working tree còn dirty trước commit `907adbf` và còn 3 file dữ liệu untracked của người dùng (`echo_profiles_comparison.png`, `outid=2-inid=21.zip`, `outid=3-inid=19.zip`). Chưa có lần chạy clean-tree sau commit cho `907adbf`.

| Stage / Run ID | Gate | Verdict | Chi tiết bằng chứng |
|---|---|---|---|
| **`harness/tests`** *(phiên trước)* | Unit tests | **PASS** | `27/27` tests OK (`3.385s`). |
| **`python`** (`20261224T164302Z-e96fa96a`) | `format_lint` | **PASS** | `ruff format --check` (12 files clean) + `ruff check` (`0` errors). |
| **`python`** (`20261224T164302Z-e96fa96a`) | `typecheck` | **PASS** | `mypy --strict` (`0` errors). |
| **`python`** (`20261224T164302Z-e96fa96a`) | `unit_test` | **PASS** | `36/36` pytest (`0` failed, `0` skipped, `4.392s`). |
| **`native_host`** (`20261224T164307Z-a1935f8f`) | `format` | **PASS** | `check_cpp_format.py`: `FORMAT OK: 17 C/C++ file(s) clean` (đã xác minh lại sau chỉnh sửa `P2-A`). |
| **`native_host`** (`20261224T164307Z-a1935f8f`) | `host_test_asan` | **PASS** | `18/18` GTest ASan+UBSan (`0` failed, `0` skipped), gồm test mới `StreamProcessorWaitsThroughStartupSilenceAndLocksOntoChirps`. |
| **`native_host`** (`20261224T164307Z-a1935f8f`) | `static_analysis` | **PASS** | `clang-tidy 23.1.8` clean toàn bộ TU first-party. |
| **`native_host`** (`20261224T164307Z-a1935f8f`) | `math_equivalence` | **PASS** | `2/2` Golden tests passed (Module D + Module A `module_a_dsp_48k.json`). |
| **`android`** (`20261224T164829Z-bf9031ed`) | `build` | **PASS** | `:app:assembleDebug` (`arm64-v8a` `libdista_logger_jni.so` liên kết `dista_core` + `PFFFT` NEON). |
| **`android`** (`20261224T164829Z-bf9031ed`) | `android_lint` | **PASS** | `:app:lintDebug` clean. |
| **`android`** (`20261224T164829Z-bf9031ed`) | `kotlin_static` | **PASS** | `:app:detekt` + `:app:ktlintCheck` clean. |
| **`android`** (`20261224T164829Z-bf9031ed`) | `jvm_test` | **PASS** | `6/6` JVM unit tests (`0` failed, `0` skipped). |
| **`android`** (`20261224T164829Z-bf9031ed`) | `elf_16kb` | **PASS** | `check_16kb_alignment.sh` (`zipalign -P 16` + toàn bộ `.so` đạt 16 KB+ page alignment). |
| **`android`** (`20261224T164829Z-bf9031ed`) | `security` | **PASS** | `:app:lintDebug` security checks clean. |
| **Layer & RT-Audio Invariants** | Static grep & diff | **PASS** | `0` `#include <android/...>/<jni.h>/<oboe/...>` trong `native-core/`; `<pffft/pffft.h>` chỉ ở `native-core/src/sonar_dsp.cpp`; `onAudioReady` không đổi. |

---

## 5. Tổng hợp Independent Audit (Cycle 1 → 2 → 3)

| Vòng | SHA audited | Verdict | Tóm tắt phát hiện & xử lý |
|---|---|---|---|
| **Cycle 1** | `e0f3de4` | `FAIL` | 2 P1 + 4 P2 (thiếu DP phase lock trong `SonarStreamProcessor`, `latest_boottime_ns_` rời rạc, `fft_size >= 3*chirp_len`, prose dấu `v_r`, worker mặc định & teardown order, off-by-one hop `process_recording`) → đã sửa trong `ad05955`. |
| **Cycle 2** | `ad05955` | `FAIL` | 2 P1 + 1 P2 + 5 P3 (thiếu cổng SNR/PSR/consistency trong `AcquirePhaseAndDrain`, race đọc `negotiated_.sample_rate_hz` trong `RunIoLoop`, lệch gốc tọa độ anchor & trim partial write, rollback OMP, parity decay Python, bound `omp_gate_half_samples`) → đã sửa và siết cặp `(ts.position - drained_startup_frames, norm.boottime_ns)` trong `907adbf`. |
| **Cycle 3** | `907adbf` | **`PASS`** | **`0` P0, `0` P1, `0` P2.** Toàn bộ `P1-A`, `P1-B`, `P2-A`, `P3-A`, `P3-B`, `P3-C` xác nhận `RESOLVED`; bất biến `native-core/`, `<pffft/pffft.h>`, zero-alloc và `onAudioReady` đều đạt. |

### Ghi chú P3 không chặn (tồn đọng nhẹ để theo dõi)
- **Mới ở Cycle 3:**
  - Hằng số ngưỡng trong `AcquirePhaseAndDrain()` (`1e-4`, `1e-9`, `5.0`, `40U`) có thể chuyển thành trường `SonarDspConfig` khi tinh chỉnh thêm.
  - Nếu `rx_ring_` (~5.4 s) bị tràn, `io_samples_pushed` có thể trôi so với `position - drained_startup_frames` theo lượng `dropped_atomic_`.
  - Tên biến `has_hw_anchor` / `hw_anchor_boottime_ns` trong `RunIoLoop` cũng được cập nhật ở nhánh `clock_gettime_fallback` (an toàn về mặt toán học vì `software_frame_idx = captured`).
  - Test bổ sung có thể bao phủ thêm từ chối white noise liên tục và kiểm thử extrapolation offset âm cho `OboeSonarLogger`.
- **Hoãn từ Cycle 2:**
  - `docs/spec/dista_proposal.md:41` còn prose cũ `v_r = -n^T v_k` (công thức code `sonar_dsp.hpp:71` dùng `+n^T v_k`).
  - `SonarDspPipeline::MatchedFilter()` chưa guard trên object moved-from.
  - `OboeSonarLogger::GetInfo()` chỉ cập nhật `dsp_dropped_in`/`dsp_dropped_out` trong `Stop()`.

---

## 6. Hạng mục còn lại (Ngoài mã nguồn Module A)

1. **Kiểm chứng Doppler thực địa (phần cứng thật):** Thu thêm 1–2 session di chuyển tay chậm (`0.1–0.5 m/s`) trên `out_id=3, in_id=19` (hiện Doppler đã được kiểm chứng mô phỏng liên tục đạt sai số cự ly `<= 0.01 mm` và vận tốc `<= 1.75 mm/s`).
2. **Stage 4 Consumer / Tích hợp UI:** Bật `LoggerConfig::enable_realtime_dsp = true` khi Module C sẵn sàng tiêu thụ `SonarDspWorker::PopOutputs()`.
3. **Module D PR #1 & Clean-tree CI:** Hoàn tất bảng OboeTester trên PR #1, sau đó chạy `python3 harness/runner.py run ci` trên máy sạch không có file untracked nếu muốn lưu artifact `result.json` trạng thái tổng thể `PASS`.
