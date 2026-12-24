# Báo cáo Triển khai Module A — Active Sonar DSP (`@module_a_imple`)

- **Ngày xuất báo cáo:** 2026-12-24
- **Repository / Branch:** `khanhpn308/dista` — `feat/module-a-sonar-dsp` (tách từ `33ef19e`)
- **Commit code Module A:** `6844f44700544189350f301527eb3545d396e2f7` (chưa push lên remote)
- **Tài liệu đặc tả đối chiếu:** [module_a_implementation_spec.md](module_a_implementation_spec.md), [dista_proposal.md](spec/dista_proposal.md) §1.2 & §1.9, [ADR-001](adr/ADR-001-architecture-and-clock-sync.md)
- **Toolchain kiểm định:**
  - Python `3.13.18` | NumPy `2.4.6` | SciPy `1.16.3` | `ruff 0.17.8` | `mypy 2.5.0` (strict) | `pytest 9.2.0`
  - C++17: `g++ 13.3.0` (Ubuntu 24.04) | CMake `3.31.10` | Ninja `1.11.1` | `clang-format 23.1.8` | `clang-tidy 23.1.8`
  - FFT vendor: `marton78/pffft` pinned SHA `c136dfb36314058c8e2fcbca5cd5a113b083ea26`
- **Trạng thái tổng thể:**
  - **Chặng 1 (Python `research/`):** **PASS** (`35/35` pytest, `mypy --strict` PASS, `ruff` PASS)
  - **Chặng 2 (Pure C++17 `native-core/` + PFFFT):** **PASS** (`14/14` GTest ASan+UBSan, `2/2` Golden Vector Python↔C++17, `clang-format 23.1.8` & `clang-tidy 23.1.8` PASS)
  - **Tích hợp Android Stage 4 (`android/`):** **BLOCKED / ngoài phạm vi** (Android SDK/NDK không cài trên runtime Colab; không chỉnh sửa `android/`).

---

## 1. Kiến trúc & Đối chiếu Spec-to-Code

| Khối / Yêu cầu Spec | File Python (`research/`) | File C++17 (`native-core/`) | Chi tiết khóa toán học & thực thi |
|---|---|---|---|
| **Typed Config & Validation** | `src/dista_research/config.py` (`SonarDspConfig`) | `include/dista/dsp/sonar_dsp.hpp` (`SonarDspConfig`) | `48 kHz`, `16–20 kHz`, `40 ms / 40 ms / 160 ms`, `N_fft = 16384`, `d_sm = 0.14 m`, `c(25°C) = 346.45 m/s`, `direct_path_exclusion_s = 1.5 ms`. |
| **1. Raw Clipping Gate** | `sonar_dsp.py::check_raw_clipping` | `sonar_dsp.cpp::CheckRawClipping` | Chạy trước lọc; chặn mẫu `>= 0.95 * full_scale` (khớp float32) và mọi giá trị `NaN`/`Inf`; xuất cờ `is_unclipped`. |
| **2. Unified FFT Bandpass + MF + Hilbert** | `sonar_dsp.py::FftMatchedFilter` | `sonar_dsp.cpp::FftMatchedFilter` (ẩn `pffft.h`) | Gộp chung `N_fft = 16384` (tránh aliasing với chirp `1920` + chu kỳ `7680`); nhân phổ băng `[k_lo, k_hi] = [5462, 6826]`, nhân `2.0` tần số dương cho Hilbert analytic envelope; tùy chọn `use_gcc_phat`. |
| **3. Motion-Adaptive Median Stacking** | `sonar_dsp.py::AdaptiveMedianStacker` | `sonar_dsp.cpp::SonarDspPipeline` (ring history) | Tĩnh (`|v_r| <= 0.05 m/s`) dùng `M = 5`; di chuyển (`|v_r| > 0.05 m/s`) tự hạ `M = 1` để tránh trôi đỉnh `16 cm` trong `0.64 s`. |
| **4. DP Calibration & Exclusion** | `sonar_dsp.py::_slice_aligned` / `process_recording` | `sonar_dsp.cpp::ProcessFrame` | Căn theo đỉnh DP, dùng `circular_medoid` dò đa chu kỳ (tránh nhiễu khởi động), cắt bỏ `1.5 ms` sau DP (triệt hoàn toàn báo giả `~0.23 m`). |
| **5. OS-CFAR + NMS + MAD-PSR** | `sonar_dsp.py::os_cfar_detect` | `sonar_dsp.cpp::OsCfarDetectInto` | `G = 32`, `N_ref = 256` (`128` mỗi bên), loại vùng `±G` quanh DP, `k = floor(0.75 * N_ref) = 192`, **hệ số hiệu chuẩn `cfar_alpha = 1.30`**, NMS `24` mẫu, `J_max = 8`, PSR median/MAD. |
| **6. Complex OMP (Sub-FWHM)** | `sonar_dsp.py::complex_omp_resolve` | `sonar_dsp.cpp::ComplexOmpResolveInto` | Kích hoạt khi `FWHM > 1.3 * FWHM_0` (`FWHM_0 = 31.09` mẫu ≈ `11.22 cm`) ở cả tĩnh và động; giải điều chế baseband trước khi nội suy tránh suy hao sóng mang `18 kHz` (`135°/mẫu`), tinh chỉnh tọa độ trực giao LS (RELAX/back-fit), `S_max = 3`, `omp_residual_tol = 0.05`. |
| **7. Doppler Pairing & TOA** | `sonar_dsp.py::pair_up_down_candidates` | `sonar_dsp.cpp::PairUpDownInto` | Cửa sổ `|Δτ - expected| <= 2.5 ms` (`|v_r| <= 1.2 m/s`), tỷ số biên độ `<= 3.0`, ghép tham lam 1–1; xuất `τ_echo = 0.5*(τ_+ + τ_-) - τ_dp + d_sm/c` và `v_r` kèm `CLOCK_BOOTTIME` (ns). |
| **CRLB / ZZB & Monte-Carlo** | `src/dista_research/bounds.py` | — (Stage 1 reference) | CRLB chính xác Proposal §1.9; ZZB dùng regularized lower incomplete gamma `gammainc(1.5, chi / (4*sqrt(2)))` để hội tụ về CRLB ở SNR cao; RNG cô lập `default_rng(seed)`. |
| **Golden Vector Equivalence** | `export_module_a_golden.py` → `module_a_dsp_48k.json` (`188.7 KB`) | `tests/golden_tests.cpp` | Kiểm tra: `reference_fwhm_samples`, `env_up`/`env_down` (64 điểm), static clutter paired candidate, Doppler `+0.40 m/s`, Complex OMP `6.0 cm / 90°`, clipping gate. |

---

## 2. Kết quả Kiểm định Thực tế trên `realme RMX3461` (10 sessions)

Cấu hình chốt: `cfar_rank_ratio = 0.75`, **`cfar_alpha = 1.30`** (giữ đúng hạng `k = 0.75 * N_ref` theo spec), `direct_path_exclusion_s = 1.5 ms`, `N_fft = 16384`.

### 2.1. Tuyến đã chốt `out_id = 3, in_id = 19` (`outid=3-inid=19.zip`)

| GT (m) | Số frame | Hit% (`±6 cm`) | Báo giả `<0.28 m` | Rank (mid) | Ước lượng (m) | Sai số (cm) | PSR (mid) | Số ứng viên |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **0.5 m** | 41 | `63.4%` | **0** | 2 | **0.539 m** | `+3.89 cm` | `2.13` | 3 |
| **1.0 m** | 74 | **`98.6%`** | **0** | 2 | **1.034 m** | `+3.42 cm` | `3.26` | 6 |
| **1.5 m** | 51 | `78.4%` | **0** | **1** | **1.510 m** | `+1.00 cm` | **`4.92`** | 5 |
| **2.0 m** | 48 | **`97.9%`** | **0** | 3 | **2.007 m** | `+0.73 cm` | `2.27` | 7 |
| **2.5 m** | 46 | **`82.6%`** | **0** | 5 | **2.513 m** | `+1.33 cm` | `1.73` | 5 |

- Thu hồi **5/5 mốc** `0.5–2.5 m` ở frame giữa, sai số **`+0.73` đến `+3.89 cm`**, **`0/260` frame** báo giả `< 0.28 m`.
- Các ứng viên còn lại (đặc biệt cụm `0.75–0.96 m` cố định trong phòng) được giữ lại an toàn để Module C lọc bằng Motion-Guided Gating.

### 2.2. Tuyến đối chứng `out_id = 2, in_id = 21` (`outid=2-inid=21.zip`)

| GT (m) | Số frame | Hit% (`±6 cm`) | Báo giả `<0.28 m` | Kết quả mid frame | Số ứng viên |
|---:|---:|---:|---:|---|---:|
| **0.5 m** | 52 | `0.0%` | 0 | `MISS` | 6 |
| **1.0 m** | 51 | `2.0%` | 0 | `MISS` | 5 |
| **1.5 m** | 46 | `0.0%` | 0 | `MISS` | 4 |
| **2.0 m** | 52 | `0.0%` | 0 | `MISS` | 3 |
| **2.5 m** | 64 | `1.6%` | 0 | `MISS` | 3 |

- Xác nhận lại `out_id=3, in_id=19` vượt trội hoàn toàn (`0/265` frame báo giả `< 0.28 m` nhờ `direct_path_exclusion_s = 1.5 ms`).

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

## 4. Bằng chứng Cổng Kiểm định Tự động (`harness/runner.py`)

> Lưu ý theo `AGENTS.md`: Khi chạy kiểm định trước commit, từng gate đều **PASS** (`0` lỗi, `0` skipped); `result.json` tổng thể báo `BLOCKED` do working tree còn dirty trước thời điểm commit `6844f44`.

| Stage / Gate | Verdict | Chi tiết bằng chứng |
|---|---|---|
| **`harness/tests`** | **PASS** | `27/27` tests OK (`3.45s`). |
| **`python.format_lint`** | **PASS** | `ruff format --check` (12 files clean) + `ruff check` (0 errors). |
| **`python.typecheck`** | **PASS** | `mypy --strict` (9 source files, 0 errors). |
| **`python.unit_test`** | **PASS** | `35/35` pytest passed (`0` failed, `0` skipped). Log: `harness/out/20261224T153936Z-caf3fee4/result.json`. |
| **`native_host.format`** | **PASS** | `clang-format 23.1.8 --dry-run --Werror` clean. |
| **`native_host.host_test_asan`** | **PASS** | `14/14` GTest passed under GCC 13 + ASan + UBSan (`0` failed, `0` skipped). |
| **`native_host.static_analysis`** | **PASS** | `clang-tidy 23.1.8` clean trên toàn bộ translation unit first-party. |
| **`native_host.math_equivalence`** | **PASS** | `2/2` Golden tests passed (Module D + Module A `module_a_dsp_48k.json`). Log: `harness/out/20261224T154207Z-62d124e3/result.json`. |
| **Layer boundary (`native-core/`)** | **PASS** | `0` `#include <android/...>`, `<jni.h>`, `<oboe/...>`. |
| **`android` (Stage 4 NDK worker)** | **BLOCKED** | Chưa cài Android SDK/NDK trong runtime Colab; ngoài phạm vi lượt triển khai này. |

---

## 5. Bước tiếp theo đề xuất

1. **Quyết định của Planner / Owner về hiệu năng Complex OMP trên ARM64:** Hiện `ComplexOmpResolveInto` chỉ cấp phát cục bộ khi có đỉnh giãn rộng (`FWHM > 1.3 * FWHM_0`), còn hot path chuẩn không cấp phát heap. Trước khi tích hợp vào worker thread Android Stage 4, có thể chuyển thêm các `std::vector` bên trong `ComplexOmpResolveInto` sang workspace cấp phát sẵn trong `SonarDspPipeline::Impl`.
2. **Thu thêm 1–2 session di chuyển tay chậm (`0.1–0.5 m/s`)** trên `out_id=3, in_id=19` để kiểm chứng Doppler thực tế (bên cạnh mô phỏng liên tục đã đạt sai số `< 0.02 mm`).
3. **Chạy lại `python3 harness/runner.py run ci`** trên máy Linux sạch (commit clean tree) để nhận verdict tổng thể `PASS`, sau đó chạy **`independent-audit`** (subagent read-only trên exact SHA) rồi mở PR `feat/module-a-sonar-dsp`.
4. **Chốt/hoàn tất OboeTester & PR #1 (Module D)** trước khi rebase/merge chuỗi nhánh `Module D → Module A → Stage 4 Android`.
