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
