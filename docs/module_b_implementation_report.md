# Báo cáo Triển khai, Kiểm chứng & Audit — Module B (VIO Frontend)

**Ngày xuất báo cáo:** `2026-12-24`  
**Repository / Branch:** `khanhpn308/dista` — `feat/module-b-vio-frontend` (tách từ `33ef19e`)  
**Audited Code SHA (Cycle 2 `PASS`):** `9d0b4990bbbc2af95045a830d053830ccca00b45`  
**Trạng thái tổng thể:** **PASS** (CI sạch toàn monorepo + Independent Audit Cycle 2 `PASS`); phần **offline replay dữ liệu thực tế `realme RMX3461` (`data/recordings/`)** ở trạng thái **`BLOCKED`** do chưa có bản ghi cục bộ trong runtime hiện tại.

---

## 1. Lịch sử Commit

| Commit SHA | Mô tả |
| :--- | :--- |
| `5008d0a` | `docs(module-b): add ADR-002 conventions and Module B VIO frontend spec` |
| `a08be31` | `feat(module-b): implement Stage 1 Python VIO frontend, Jacobians, tests, and golden vectors` |
| `69be26c` | `feat(module-b): implement pure C++17 VIO frontend with Eigen 5.0.1 and golden equivalence` |
| `572dfe0` | `feat(module-b): add Android NDK VioFrontendWorker, JNI facade, and Camera2 schema_version 2 metadata` |
| `9d0b499` | `fix(module-b): remediate independent audit findings (F-01..F-10)` |

---

## 2. Môi trường & Toolchain (`DOCTOR PASS`)

- **Python (`research/`):** Python `3.13.18`, `ruff 0.17.8`, `mypy 2.5.0` (strict), `pytest 9.2.0`
- **C++17 (`native-core/`):** `g++ 13.3.0`, CMake `3.31.10`, Ninja `1.11.1`, `clang-format 23.1.8`, `clang-tidy 23.1.8`
  - **Eigen:** `5.0.1`, pinned commit SHA `bc3b39870ecb690a623a3f49149a358b95c5781d` (`SYSTEM PUBLIC`, zero `-ffast-math`, zero OpenCV, zero `#include <android/...>`, `<jni.h>`, hoặc `<oboe/...>` trong `native-core/`)
- **Android (`android/`):** JDK `21.0.13.1`, `platforms;android-37.0`, `build-tools;36.0.0`, `ndk;29.0.14206865`, `cmake;3.31.6`, Gradle `9.6.0`

---

## 3. Quyết định Thiết kế Spec (Planner Authority — Option B)

- **Affine-invariant zero-mean contrast-normalized IC-KLT (§3.1):**
  - Nâng cấp bộ theo dõi điểm đặc trưng từ IC-KLT chuẩn sang dạng bất biến affine (khử trung bình và chuẩn hóa độ tương phản): sử dụng hệ số $\gamma = s_T / s_I$ với ngưỡng ổn định $s_T, s_I \ge 10^{-3}$, đồng thời giữ ma trận Hessian $\mathbf{H}_{\text{LK}}$ ở thang cường độ $[0, 255]$.
  - **Lý do:** Xử lý thay đổi độ sáng Auto-Exposure (AE) **nhân tính** (`0.85×–1.15×`) của Camera2 trên thiết bị thật.
  - **Hiệu quả:** RMSE tracking giảm từ `0.21–0.28 px` xuống `0.0437–0.0445 px`.

---

## 4. Kết quả Full Clean-Tree CI

Nguồn bằng chứng: `harness/out/20261224T200058Z-bf1482d4/result.json` (`status: PASS`, `dirty: false`).

### 4.1. Python Stage 1 (`research/`)
- `format_lint` (`ruff`): **PASS**
- `typecheck` (`mypy --strict`): **PASS**
- `unit_test` (`pytest`): **PASS** — **36/36 passed**, 0 failed, 0 skipped

### 4.2. Native Host Stage 2 (`native-core/`)
- `format` (`clang-format`, 29 files clean): **PASS**
- `host_test_asan` (`dista_core_tests`, ASan + UBSan): **PASS** — **15/15 passed**, 0 failed, 0 skipped, 0 warnings
- `static_analysis` (`clang-tidy`, exit 0): **PASS**
- `math_equivalence` (`dista_golden_tests`): **PASS** — **6/6 passed**, 0 failed, 0 skipped

### 4.3. Android Stage 2 (`android/`)
- `build` (`:app:assembleDebug`): **PASS**
- `android_lint`: **PASS**
- `kotlin_static` (`detekt` + `ktlintCheck`): **PASS**
- `jvm_test` (`:app:testDebugUnitTest --rerun-tasks`): **PASS** — **7/7 passed**, 0 failed, 0 skipped
- `elf_16kb`: **PASS** (`ZIPALIGN 16KB OK`, 4/4 `arm64-v8a` `.so` aligned: `libc++_shared.so`, `libandroidx.graphics.path.so`, `liboboe.so`, `libdista_logger_jni.so`)
- `security`: **PASS**

---

## 5. Kết quả Định lượng so với §6.3 Gates

### 5.1. IC-KLT `640×480` Homography Warp (gate `< 0.15 px`)

| Điều kiện ánh sáng | RMSE (`px`) | Số track hợp lệ | Gate `< 0.15 px` |
| :--- | :---: | :---: | :---: |
| `gain=1.00, off=0` | `0.0440` | `87` | **PASS** |
| `gain=1.00, off=+30` | `0.0445` | `87` | **PASS** |
| `gain=1.00, off=-30` | `0.0444` | `87` | **PASS** |
| `gain=0.85, off=0` | `0.0437` | `87` | **PASS** |
| `gain=1.15, off=0` | `0.0441` | `87` | **PASS** |

### 5.2. Gyro Derotation & $\alpha_z$ (`ADR-002 §3`)
- **Pure rotation (`60 deg/s`):** residual `0.000 px` (gate `< 0.2 px/frame`), `|alpha_z| = 0.000 s^-1` (gate `< 0.02 s^-1`) — **PASS**
- **Approach (`+0.3 m/s`, `Z=1.5 m`):** `+0.20155 s^-1` (relative error `0.775%` < `10%`) — **PASS**
- **Recede (`-0.3 m/s`, `Z=1.5 m`):** `-0.19891 s^-1` (relative error `0.547%` < `10%`) — **PASS**

### 5.3. Structure Tensor White-Wall Degeneracy
- Thử nghiệm ở `sigma_I = 1.5, 2.5`: `100%` bị từ chối (`lambda_min < 2500`, `cov = None`) — **PASS**

### 5.4. Central Finite-Difference Jacobians (gate `< 1e-6`)

| Nhóm Jacobian | Python | C++17 | Gate `< 1e-6` |
| :--- | :---: | :---: | :---: |
| 5 IMU bias | `2.227e-10` | `2.082e-10` | **PASS** |
| 10 IMU state | `2.849e-10` | `4.249e-11` | **PASS** |
| 6 visual | `1.831e-10` | `3.719e-11` | **PASS** |

### 5.5. Monte-Carlo IMU Covariance & Planar Homography
- **Monte-Carlo IMU covariance** (300 seeded trials, 9-DoF): tỷ số `empirical / theoretical std` nằm trong `[0.898, 1.041]` — **PASS**
- **Two-step plane init & plane-switch:**
  - Noiseless: `0.0000°` (gate `< 0.1°`) — **PASS**
  - Noisy (`0.3 px`): `0.2630°` (gate `< 1.5°`) — **PASS**
  - Hướng pháp tuyến: `n_C0^T e3 > 0` — **PASS**
  - Plane-switch kích hoạt đúng tại `N_fail = 3` trên `H_ji(X_hat)` — **PASS**

### 5.6. Golden Vector Equivalence
File: `research/golden_vectors/module_b_vio_frontend.json` (`76,916 bytes`, `seed=20261224`).

| Nhóm kiểm thử | Precision | Sai số đo được | Gate |
| :--- | :---: | :--- | :---: |
| `camera_model` | `f64` | `max_abs=0`, `max_rel=0` | **PASS** |
| `so3_s2` | `f64` | `max_abs=2.22e-16`, `max_rel=7.93e-16` | **PASS** |
| `imu_preintegration` | `f64` | `max_abs=2.22e-16`, `max_rel=3.71e-11` | **PASS** |
| `vision_klt` | `f32/f64` | `max_pyr_rel=0`, `max_coord_abs_px=3.81e-6 px`, `max_fb_abs_px=3.49e-6 px`, `max_lmin_rel=2.96e-8`, `max_cov_rel=1.03e-8`, `flow_max_abs=2.11e-15`, `flow_max_rel=8.79e-13` | **PASS** (`1e-3 px`, `1e-4`) |
| `planar_homography` | `f64` | `max_abs=4.30e-14`, `max_rel=2.87e-13` | **PASS** |

---

## 6. Tóm tắt Independent Audit

### Cycle 1 (`572dfe0`) — **`FAIL`**
Phát hiện **2 P1**, **4 P2**, và **4 P3**:
- **P1:** `F-01` (IMU pruning trên non-keyframe), `F-02` (dead non-keyframe replenish)
- **P2:** `F-03` (`output_ring_` vector allocation), `F-04` (full-ring drop khi luma buffer không hợp lệ), `F-05` (thiếu request Camera2 `DISTORTION_CORRECTION_MODE_OFF`), `F-06` (mutex trong `PushImuSample`)
- **P3:** `F-07..F-10`

### Cycle 2 (`9d0b499`) — **`PASS`**
- **0 P0, 0 P1, 0 P2**
- `F-01..F-08` & `F-10`: **`CLOSED`**
- `F-09`: partial P3 (direct host unit tests cho `VioFrontendWorker` tạm hoãn)
- 4 ghi chú P3 không chặn: `N-01..N-04`

---

## 7. Trạng thái Dữ liệu Thực tế (`realme RMX3461`) & Việc Còn Lại

- **Offline `realme RMX3461` captures (`data/recordings/`):** **`BLOCKED`**
  - Các bản ghi thực tế không có mặt cục bộ trong runtime hiện tại.
  - Bộ loader đã được kiểm chứng trên synthetic Module D sessions với cả `schema_version: 1` và `schema_version: 2`; sẵn sàng chạy lại ngay sau khi khôi phục release `handoff-recordings-20261223`.
- **Các cải tiến P3 follow-up (không chặn):**
  - `F-09`: thêm direct host unit tests cho `VioFrontendWorker`.
  - `N-01`: đồng bộ pre/post-replenish `num_valid_tracks`.
  - `N-02`: bỏ kiểm tra validate lặp trong `CopyStridedLumaSafe`.
  - `N-03`: dọn `_last_pyr` / `_last_tracks` và `k_replenish`.
  - `N-04`: bổ sung ghi chú về hợp đồng `ByteBuffer.position() == 0`.
- **Đo hiệu năng CPU trên thiết bị thật (Stage 4):**
  - Ngân sách mục tiêu `2.5–5.0 ms/frame` (vision/KLT) và `< 0.2 ms/keyframe` (IMU preintegration) trên lõi Cortex-A7x sẽ được đo trong bước kiểm chứng phần cứng vật lý Stage 4.
