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

## Run #8 — 2026-12-26

**CI FAIL.** [Run #8](https://github.com/khanhpn308/dista/actions/runs/51945903474), job `160606697265`, attempt 1, finished at 19:37:52 ICT. The [machine result](evidence/module_cd_run_51945903474_result.json) records clean initial and final trees at `d4dcb61bb9adfef92c50a2978102d76a0f99ec03`. The downloaded [evidence ZIP](https://github.com/khanhpn308/dista/actions/runs/51945903474/artifacts/17912137413) SHA-256 `9a8b2f8f08a77574b84ef566b6ade253b25ff757ccdcdf40fae99d193dd7fdb8` matches both artifact metadata and the job log.

All 13 gates and 16 commands executed. Twelve gates passed and 15 commands exited 0. Raw test reports show 159 executed, 158 passed, one failed, and zero skipped. This includes 101 Python tests (100 passed), 39 ASan/UBSan native, 12 native golden-vector and seven JVM tests. All six Android gates passed, including Kotlin static checks and 16 KB ZIP/ELF alignment.

The sole failure was `research/tests/test_module_b.py::test_module_b_golden_vector_determinism_and_size`. Its exact comparison found an SVD rotation entry of `0.99630255845873` in the fixture and `0.99630255845874` in the regenerated payload. [Actual failure excerpt](evidence/module_cd_run_51945903474_python_failure_excerpt.log). Runs #6 and #7 passed this test, and the Run #8 diff has no changes to the Python tree, fixtures, toolchain pins or harness. The source of the numerical variation is unconfirmed.

The exact source archive rehashed as Git tree `afe794eb4f469c6c2c7560725720f217b9d553de`. Default Measure mode reads the real WAV/anchors, camera data and IMU through `NativeSessionMeasurement`. After STOP, `MeasureSession` derives distance from SonarStreamProcessor, VioFrontend and SwfBackend; invalid captures can return no result. The workflow skipped APK verification and upload after the Python failure. There is no APK artifact for independent hash, signature, alignment or manifest checks.

**Owner decision pending.** One unchanged rerun on the same source SHA would test recurrence. A Module B numerical-determinism correction needs its own scope. The approved C+D plan leaves estimator math and test criteria intact. The historical audit remains **FAIL**. Full Monte Carlo, Stage 4 and physical device acceptance remain pending.

## Run #8 attempt #2 terminal verification — 2026-12-26

**Automated CI PASS** on the unchanged exact clean candidate `d4dcb61bb9adfef92c50a2978102d76a0f99ec03`. [Run #8 attempt 2](https://github.com/khanhpn308/dista/actions/runs/51945903474/attempts/2), job 160628172134. All 13 gates, all 16 commands and all 159 tests passed (101 Python, 39 sanitized native, 12 golden, 7 JVM), zero failures/errors/skips. All 27 harness self-tests passed. [Raw result](evidence/module_cd_run_51945903474_attempt2_result.json). Attempt #1 failure remains historical; the unchanged rerun passed the previously failing SVD equality test. Root cause of the numerical variation remains unconfirmed.

- Evidence ZIP [17915285041](https://github.com/khanhpn308/dista/actions/runs/51945903474/artifacts/17915285041) SHA-256 `a622dc3e5f86a9d03fc69406b664322002f9da5894fc35835dfafa2007e24e2d`. APK ZIP [17914069147](https://github.com/khanhpn308/dista/actions/runs/51945903474/artifacts/17914069147) SHA-256 `a4a1d30a517e18dbac1a0db4afea24fe0e8d7bffb3950db816095c53d71335cc`. Both independently verified against metadata and job logs. Provenance run_attempt=2 and initial/final clean SHA confirmed.
- APK SHA-256 `611a651e4e2b28fe278db7c4af919e83ad8c0eb31b12f3c6d3c4ca1ca9508e0e`, size 48,287,696 bytes, matched CI hash file. APK ZIP integrity, debug v2 signature (Android Debug, one signer), zipalign -c -P 16 -v 4 and all native ELF LOAD alignments 0x4000 passed independently. Manifest: Dista Experimental, com.dista.logger, 0.1.0, minSdk 28, target 37, arm64-v8a; camera, microphone and high-sampling-rate sensors. 
- Exact source tree `afe794eb4f469c6c2c7560725720f217b9d553de` independently reconstructed. NativeSessionMeasurement and actual WAV/anchor/luma/frame/IMU input path, MeasureSession using SonarStreamProcessor, VioFrontend and SwfBackend, default Measure screen and 6-second capture confirmed. APK DEX contains NativeSessionMeasurement and JNI library exports its nativeMeasure symbol. Valid output requires a fresh accepted acoustic packet and valid IMU, or returns explicit failure. No physical accuracy measurement yet.
- Delivered experimental debug APK for owner device trial. Aim at wall, stay still at onset, start six-second measurement, move slowly, wait for STOP processing and compare to a tape measure. Historical audit FAIL retained. Full MC, formal Stage 4 and physical acceptance remain pending. No release publication or main merge.

## Owner device observation and revised performance target — 2026-12-26

Owner tested the delivered integrated experimental APK from Run #8 attempt 2 (`d4dcb61bb9adfef92c50a2978102d76a0f99ec03`). The phone was held stationary on a camera tripod at a reported nominal 0.500 m reference distance from the wall. The supplied screenshot shows:

| Metric | Observed/reported |
| --- | --- |
| Nominal reference distance (owner-reported) | 0.500 m |
| Displayed distance | 0.507 m |
| Signed deviation from nominal | +0.007 m (+1.4%) |
| Estimated standard deviation | 0.013 m |
| Accepted echoes / IMU updates | 11 / 81 |
| Keyframes / visual observations | 81 / 2,490 |
| Selected audio route | Bottom speaker / bottom microphone |
| Post-capture processing (owner-reported) | Approximately 480 s (8 min) |

This is one exploratory physical measurement; no verified reference instrument precision, repeatability or latency profile is available. The displayed sigma is not an empirical accuracy bound. The historical APK uses offline processing after the six-second capture, and the owner rejects the observed processing delay. The causes of the latency remain to be instrumented.

**Owner requirement:** process actual sonar, optical flow and IMU data and SWF fusion online during the six-second capture; publish the valid fused distance or explicit failure when those six seconds end. No additional batch processing after STOP. [ADR-003: six-second end-to-end measurement](adr/ADR-003-six-second-online-measurement.md) specifies the target and required device evidence. The target is not implemented or accepted on the current APK. Formal Stage 4, physical acceptance, full MC and historical audit FAIL remain separate from Run #8 attempt 2 automated CI PASS.
