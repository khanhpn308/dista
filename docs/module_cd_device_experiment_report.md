# Dista C + D device experiment

## Run #6 — 2026-12-26

**CI FAIL.** [Run #6](https://github.com/khanhpn308/dista/actions/runs/51929747939), job `160555830326`, attempt 1, finished at 17:02:13 ICT. The initial and final trees in [result.json](evidence/module_cd_run_51929747939_result.json) were clean at `f1d9bc5265e84606cdba619f4e10e3e29b8722ee` on `feat/module-c-swf-backend`. The [evidence ZIP](https://github.com/khanhpn308/dista/actions/runs/51929747939/artifacts/17904999534) independently hashed to `d261d719246bcd0d9f0c56f0e4d5d2a3888590fb63db9b6b111f106f0c29c5f9`, matching the job log and artifact metadata.

| Stage | Gates passed | Tests executed |
| --- | ---: | ---: |
| Python | 3/3 | 101 |
| Native host | 4/4 | 39 ASan/UBSan + 12 golden |
| Android | 5/6 | 7 JVM |
| Total | 12/13 | 159 |

All 16 harness commands ran. Fifteen exited 0. Executed tests had zero failures, errors and skips. The 27 harness self-tests also passed. Android build, lint and the 16 KB ZIP/ELF alignment gate passed. The [Detekt log](evidence/module_cd_run_51929747939_detekt.log) records the sole failing command (exit 1).

- `SessionCoordinator.kt:97` exceeds the condition limit (four operands, maximum three).
- `LoggerScreen.kt:27` fails `MatchingDeclarationName` for the `LoggerScreenActions` declaration.

The workflow skipped APK verification and upload after the gate failed. No Run #6 APK artifact is available to hash or independently inspect for signing, alignment or manifest.

The downloaded source archive rehashed as Git tree `fc534bfd745a9a581df211b6be366663a06b68fc`, matching the exact commit. Measure mode defaults on. After STOP, `SessionCoordinator` sends session WAV, audio timing anchors, Camera2 luma and frame metadata, and accelerometer/gyroscope data through `NativeSessionMeasurement` and JNI. `MeasureSession` runs `SonarStreamProcessor`, `VioFrontend` and `SwfBackend` and requires valid IMU and a fresh accepted acoustic update to produce a distance. The host test uses synthetic inputs to exercise this path and no-echo rejection. Physical accuracy remains untested.

## Scoped Kotlin remediation

The approved [experiment plan](PLAN_module_cd_device_experiment.md) covers Android build verification. The follow-up source commit groups the existing recording/session eligibility check and moves `LoggerScreenActions` unchanged into a matching file. The guard was checked across all 16 Boolean/nullability combinations. Exact-commit pinned CI is required for the new verdict. Existing pins, gates, sanitizers and tolerances apply.

Historical independent audit remains **FAIL**. Full Monte Carlo, formal Stage 4 acceptance, physical device acceptance and Release remain pending.

## Run #7 — 2026-12-26

**CI FAIL.** [Run #7](https://github.com/khanhpn308/dista/actions/runs/51932979622), job `160565998422`, attempt 1, finished at 17:34:25 ICT. The initial and final Git status in [result.json](evidence/module_cd_run_51932979622_result.json) was clean at `7eb1380836f2cc42d76b2eb5d0e2d853f3dfeab2`. Downloaded [evidence ZIP](https://github.com/khanhpn308/dista/actions/runs/51932979622/artifacts/17907580598) SHA-256 `64853165531a0fc08a03f99a70852105c4d17bf53e5ba23f4e2cd315f518c372` matches artifact metadata and job log.

All 13 gates and 16 commands executed. Twelve gates passed; 15 commands exited 0. The 159 tests (101 Python, 39 sanitized native, 12 golden, 7 JVM) had zero reported failures, errors or skips, cross-checked against the raw reports. The Android build and 16 KB alignment gate passed. Detekt passed and KtLint failed on 15 formatting diagnostics across the measurement facade, coordinator and screen. [Kotlin static analysis log](evidence/module_cd_run_51932979622_kotlin_static.log). The workflow skipped APK verification and upload after the failure. APK hash, signing and binary manifest inspection remain pending.

The exact source archive rehashed as Git tree `02abaa73aca17b701f357a0b6c21d611547e9fa4`. Default Measure mode still passes actual captured audio, timing, camera and IMU data through `NativeSessionMeasurement` to the A/B/C pipeline after STOP.

The follow-up source commit applies KtLint formatting only to the three files identified by CI. Standalone KtLint 1.8.0 reproduced all 15 CI diagnostics and passed on the three formatted files. The standalone check differs from the Gradle gate and also flags rules on untouched files that the CI log did not report. Full verdict depends on the next exact-commit CI result. No toolchain, gate, sanitizer, tolerance or measurement logic edits were needed. Historical audit remains **FAIL**. Full Monte Carlo, Stage 4 and physical acceptance remain pending.
