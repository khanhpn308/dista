---
trigger: glob
globs: "native-core/**, android/**/cpp/**, **/*.cpp, **/*.hpp, **/*.h, **/CMakeLists.txt"
description: "C++17 architecture boundaries, numerical stability, Eigen/PFFFT/NEON, JNI memory safety, and native testing rules."
---
# 30-cpp-numerical-jni

## Strict Layer Boundary (Anti-Slop)
- `native-core/` MUST compile cleanly on Linux x86_64 host with **ZERO** `#include <android/...>`, `<jni.h>`, or `<oboe/...>`.
- `android/app/src/main/cpp/` is a thin platform/JNI/Oboe adapter that links `native-core` as a static library. Never duplicate DSP or SWF math inside JNI glue code.
- Use target-based CMake (`target_compile_features(... PUBLIC cxx_std_17)`, private warning flags `-Wall -Wextra -Wpedantic` on first-party targets only). Exclude third-party trees (Eigen, PFFFT, GoogleTest) from first-party `-Werror` and `clang-tidy`.

## Numerical Precision, Stability & ARM NEON
- **Precision policy:**
  - Use **`double`** (IEEE-754 float64) for $SO(3)$ IMU Preintegration, SWF Levenberg–Marquardt, Schur Complement Marginalization (FEJ), Homography SVD, and Adaptive ESKF covariance updates to prevent numerical conditioning loss.
  - Use **`float`** (float32 + ARM64 NEON SIMD) for high-rate Audio DSP (Chirp, Band-pass, PFFFT Matched Filter, OS-CFAR) and IC-KLT image pyramid processing where validated against `golden_vectors/`.
- **NEVER enable blanket `-ffast-math`** (or `-Ofast`): it breaks `std::isnan`/`std::isfinite` checks and introduces non-deterministic drift in IMU/Schur algebra. Any localized SIMD optimization must preserve finite guards and pass golden equivalence.
- **Mandatory numerical guards:**
  - Validate `std::isfinite()` at sensor ingress and state update boundaries; never allow `NaN`/`Inf` into SWF state or covariance.
  - In Schur FEJ eigendecomposition, zero eigenvalues $\le \epsilon$ as specified in Proposal §1.7; in ESKF, use Joseph-form covariance update (§1.10).
  - Preallocate workspace buffers in hot loops (Audio DSP, Vision KLT, SWF solver); zero heap allocations per frame/tick after `Init()`.

## C++17 Ownership & JNI Safety
- Use RAII, value semantics, and `std::unique_ptr` outside RT callbacks; forbid owning raw pointers, unchecked casts, signed integer overflow, and unchecked buffer/frame/channel bounds.
- JNI (`android/app/src/main/cpp/`):
  - Never cache or share `JNIEnv*` across threads; manage local/global refs deterministically (`DeleteLocalRef` in loops, `DeleteGlobalRef` on teardown).
  - Check `env->ExceptionCheck()` after every JNI call that may throw; validate native handles (`jlong`) before dereference and make `close()`/`destroy()` idempotent.
  - Never call JNI from the real-time audio callback thread.

## Verification Requirements
- Every first-party native target must pass `clang-format --dry-run --Werror`, `clang-tidy` (using generated `compile_commands.json` and `.clang-tidy`), Linux host GoogleTest under **ASan + UBSan** (`-fsanitize=address,undefined`), and **Python↔C++ `golden_vectors/` equivalence tests**.
