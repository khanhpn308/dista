# Dista Quality Gates & Acceptance Criteria

- **PASS:** Requirement proven by fresh, reproducible evidence bound to a clean candidate `git HEAD` SHA.
- **FAIL:** Executed command, test assertion, sanitizer, or blocking audit finding failed.
- **BLOCKED:** Missing setup/tool/device/approval, dirty git working tree, stale report, zero tests executed, or disabled stage.

## Stage Gate Matrix

| Stage | Gate | Automated Enforcement |
|---|---|---|
| **Python (`research/`)** | `format_lint` | `ruff format --check` + `ruff check` |
| | `typecheck` | `mypy research/src` |
| | `unit_test` | `pytest --junitxml=...` (`executed >= 1`, `failures == 0`, `skipped == 0`), includes finite-diff Jacobians ($< 10^{-6}$), manifold invariants, and degeneracy tests |
| **Native (`native-core/`)** | `format` | `clang-format --dry-run --Werror` on all first-party C/C++ files |
| | `static_analysis` | `clang-tidy` with `compile_commands.json` and `.clang-tidy` (`HeaderFilterRegex` scoped to first-party) |
| | `host_test_asan` | CMake + Ninja + GoogleTest under `-fsanitize=address,undefined` (`gtest_output=json`, `executed >= 1`) |
| | `math_equivalence` | GoogleTest comparing C++17 blocks against `research/golden_vectors/` within documented `rtol`/`atol` |
| **Android (`android/`)** | `build` | `./android/gradlew -p android :app:assembleDebug` (`arm64-v8a`, Oboe Prefab `c++_shared`, `minSdk = 28`) |
| | `android_lint` | `./android/gradlew -p android :app:lintDebug` |
| | `kotlin_static` | Detekt 2.0 (`harness/config/detekt.yml`, `maxIssues: 0`) + Ktlint |
| | `jvm_test` | Gradle JUnit XML parsed (`executed >= 1`, `failures == 0`, `skipped == 0`) |
| | `elf_16kb` | `check_16kb_alignment.sh` verifying `LOAD` align `2**14` (16 KB) and `zipalign -c -P 16 -v 4` |
| | `security` | Android Lint security checks + `android-jni-security` & `android-permissions-security` audit |

## Hardware & Mathematical Acceptance (Tier 2)
- **Monte-Carlo (Stage 1/3):** $\ge 100$ seeded trials/config; verify empirical RMSE against **CRLB** & **ZZB** and **NEES** within 95% $\chi^2$ consistency bounds.
- **Audio RT Budget (Stage 2/4):** $T_{\mathrm{budget}} = N_{\mathrm{frames}} / f_s$. Keep `onAudioReady` $< 25\%$ of $T_{\mathrm{budget}}$ with zero xruns under target workload; verify on physical Android devices (never emulator-only claims) using `harness/templates/DEVICE.md`.
- **3-Thread ARM Compute Budget (Proposal §3.5):** Real-time update rate $\ge 15\text{–}30\,\text{Hz}$ (total CPU budget well within ARM Cortex-A7x target, measured on physical hardware via `android-profiler` / Perfetto).
