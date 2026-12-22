---
name: dista-native-dsp-fusion
description: >-
  Implement, optimize, and verify Dista's pure C++17 native-core/ (PFFFT/NEON DSP, IC-KLT,
  SO(3) IMU preintegration, Eigen SWF + Schur FEJ), thin JNI adapter, ASan/UBSan host tests,
  Python golden-vector equivalence, and 16 KB ELF page-size compliance.
---
# dista-native-dsp-fusion

Use for all C++17 work in `native-core/` and JNI/CMake adapters in `android/app/src/main/cpp/`. Read rules `30-cpp-numerical-jni` and `50-build-ci-security`, plus upstream skill `android-jni-security` when touching JNI.

## Procedure
1. **Enforce Architecture Boundary First:**
   - Implement ALL signal processing, KLT, IMU preintegration, SWF, and ESKF algorithms inside `native-core/` with **ZERO** `#include <android/...>`, `<jni.h>`, or `<oboe/...>`.
   - Keep `android/app/src/main/cpp/` strictly to Oboe stream hosting, `CLOCK_BOOTTIME` bridge, and a narrow JNI facade linking `native-core`.
2. **Apply Numerical Precision & Zero-Allocation Discipline:**
   - Use `double` for $SO(3)$ IMU preintegration, SWF LM, Schur FEJ, Homography SVD, and ESKF.
   - Use `float` (ARM64 NEON via `marton78/pffft` and Eigen) for Audio DSP and KLT pyramids only where tolerance is verified against `research/golden_vectors/`.
   - Preallocate all scratch buffers in `Init()`; zero heap allocations per audio/vision/SWF tick; validate `std::isfinite()` at ingress/state boundaries; never use blanket `-ffast-math`.
3. **Verify on Linux Host Before Touching Android:**
   - Build `native-core/` with CMake + Ninja + `CMAKE_EXPORT_COMPILE_COMMANDS=ON` and first-party `-Wall -Wextra -Wpedantic`.
   - Run `python3 harness/runner.py run native_host` to execute:
     - `clang-format --dry-run --Werror`
     - `clang-tidy` (using `.clang-tidy` with `HeaderFilterRegex`)
     - GoogleTest unit tests under **ASan + UBSan** (`-fsanitize=address,undefined`)
     - **Golden-vector equivalence tests** against `research/golden_vectors/`
4. **Verify Android Packaging & 16 KB Alignment (Stage 2/4):**
   - Link Oboe via Prefab (`find_package(oboe REQUIRED CONFIG)`, `-DANDROID_STL=c++_shared`).
   - Run [check_16kb_alignment.sh](./scripts/check_16kb_alignment.sh) on built APKs (`lib/arm64-v8a/*.so`) to verify both ELF `LOAD` alignment (`2**14` = 16384) and `zipalign -c -P 16 -v 4`.
5. **Audit JNI Boundary:**
   - Invoke `android-jni-security` checks for handle validation, local/global ref hygiene, `ExceptionCheck()`, and thread safety before handing off to `independent-audit`.
