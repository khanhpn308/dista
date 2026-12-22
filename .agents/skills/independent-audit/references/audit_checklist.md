# Independent Audit Checklist (Dista Anti-Slop, Math & RT Lenses)

Read this checklist in full during `independent-audit`. Never edit code while auditing.

## 1. Spec-to-Code & Mathematical Fidelity
- [ ] Every formula matches `docs/spec/dista_proposal.md` (coordinate frame convention $W/B/C$, Hesse plane $n^\top p + d = 0$, right-perturbation $\boxplus$ on $SO(3) \times S^2$).
- [ ] Analytic Jacobians ($J_a, J_v, J_{\mathrm{IMU}}$) have passing finite-difference unit tests ($< 10^{-6}$ error) — not hand-waved or skipped.
- [ ] Schur Complement marginalization enforces First-Estimates Jacobian (FEJ) linearization point and zeroes eigenvalues $\le \epsilon$.
- [ ] Precision policy obeyed: `double` for IMU preintegration, SWF, Schur FEJ, Homography SVD, ESKF; no blanket `-ffast-math`; `std::isfinite()` guards at ingress/update boundaries.
- [ ] No unexplained magic numbers (physical constants, OS-CFAR parameters, Huber/Cauchy thresholds have explicit units in typed configs).

## 2. Real-Time Audio, Camera2, IMU & Clock Sync
- [ ] Reachable call graph of Oboe `onAudioReady` has ZERO heap allocation/free, mutex/lock/wait, sleep, file/network I/O, logging, JNI, or unbounded loops.
- [ ] Lock-free queue between RT audio callback and DSP worker has bounded capacity, documented SPSC/MPSC discipline, and explicit overflow counter.
- [ ] Stream `open`/`start`/`stop`/`close`/reconnect serialized off RT thread; callback object lifetime outlives stream teardown; `InputPreset::Unprocessed` + negotiated properties queried (not assumed).
- [ ] All cross-sensor timestamps use `CLOCK_BOOTTIME` (ADR-001), Camera2 `SENSOR_INFO_TIMESTAMP_SOURCE` checked, monotonic ordering enforced, and `Image.close()` guaranteed in `try/finally`.

## 3. Architecture Boundary, Memory & JNI Security
- [ ] `native-core/` has ZERO `#include <android/...>`, `<jni.h>`, or `<oboe/...>`.
- [ ] Compose UI has ZERO native handles, hardware calls, or main-thread blocking I/O.
- [ ] JNI checks `ExceptionCheck()`, validates native handles, deletes local/global refs, never shares `JNIEnv*` across threads, and validates all array/buffer bounds.
- [ ] Minimum permissions (`RECORD_AUDIO`, `CAMERA`, `HIGH_SAMPLING_RATE_SENSORS`), no unintended `android:exported="true"`, no raw mic/camera data leaked or committed.

## 4. Anti-Slop & Test Quality
- [ ] Diff strictly scoped to approved `PLAN.md`; zero dead code, speculative wrappers, unused parameters, or unrelated reformatting.
- [ ] Zero swallowed exceptions, disabled lint rules, `#pragma` warning suppressions, or weakened test tolerances.
- [ ] Tests verify real behavior, edge/degenerate regimes (textureless wall, clipped sonar, invalid inputs, disconnects), and nonzero test counts—not tautological mocks.
