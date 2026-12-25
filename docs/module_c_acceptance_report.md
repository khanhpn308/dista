# Module C acceptance follow-up — evidence and gate decision

- Recorded: 2026-12-26T04:25:33.911269+07:00 (Asia/Saigon)
- Branch: `feat/module-c-swf-backend`
- Exact clean candidate tested: `39749a1c2dbbebf086b22b3f4625d4463780bc81` (tree `8ca311372a1c9578f3bb12731376f4671f7ea8e7`)
- Base: `981b87318c94b925d61d17a07d2641efbbd2c1d4`
- Scope: owner-approved acceptance and remediation, [approved plan](PLAN_module_c_acceptance.md); original [remediation report](module_c_remediation_report.md) remains historical evidence.
- **Overall acceptance: BLOCKED / NO-GO for release, independent audit, Stage 4 or Module C physical-device acceptance.** Required gates have not all passed.

## 1. Defects, fixes, and regression evidence

| Baseline issue | Fix | Evidence |
| --- | --- | --- |
| 4 pre-existing strict-mypy diagnostics | Explicit float64 NumPy array interfaces in SO(3), VIO, ESKF and golden exporter | Full candidate mypy PASS |
| Module B golden exact JSON serialization mismatch: 56 expected float leaves differed, max absolute delta 1.0963452368e-15; no non-numeric diffs | Canonicalize only expected-output subtrees to 14 decimal places; migrate existing reference itself, not regenerate it to match current estimator. 490 float cells changed, max abs change 7.1054273576e-15, far below unchanged float64 atol 1e-10. Add precision metadata and regression test. | Exact equality test retained; all inputs/tolerances unchanged; Python 97/97 PASS; C++ equivalence remains subject to native gate. |
| Android plugin resolution and native sanitizer environment | Investigated environment, installed verified pinned SDK/Gradle, tested network and LSan independently; no dependency downgrade, no ignored sanitizer, no blind source changes. | Doctor PASS, Maven resolution still FAIL, LSan trivial probe fails. |

Baseline Python harness `20261225T210421Z-5f9770a4`: FAIL (95/96 unit tests, 4 mypy diagnostics). Candidate exact clean Python harness `20261225T210730Z-03e7727c`: PASS, all 3 gates, 97 tests, 0 failures/errors/skipped. Harness self-tests 27/27 successful. Existing simulation output unchanged in all 168 matched preliminary rows (24 per SNR), checked against exact candidate rows including innovations and reset counts. Those baseline rows are not counted in the final 700-trial sweep.

## 2. Required gate evidence

| Gate | Result |
| --- | --- |
| Environment doctor | PASS: exact pinned SDK packages, Gradle 9.6.0 wrapper, JDK 21, version catalog |
| Python format/lint, strict typecheck, unit tests | PASS / PASS / PASS |
| Native host | BLOCKED; format: PASS; host_test_asan: not completed; static_analysis: not completed; math_equivalence: not completed |
| Android build, lint, kotlin static, JVM, ELF 16 KB, security | FAIL (six official gates; see diagnostics) |
| MC statistical consistency | PASS, 700/700 trials, 14/14 estimator/SNR gates |
| Independent audit | BLOCKED until all required gates PASS |
| Stage 4 real-time device work | BLOCKED / not in this acceptance scope |

[Original harness result JSON, environment diagnostics, and test evidence](evidence/module_c_acceptance_gates_20261226.json). The preserved profile hash is `7d92053d55e99c8a62e9fabd88f396aaf7eca18c0e0ed9a744322df8cdcbf8a0`; no gate thresholds or dependency pins were changed.

**Native:** Official run `20261225T210842Z-5507fe78`, unmodified RelWithDebInfo ASan/UBSan configuration, CMake configure succeeded with exact pinned PFFFT/Eigen/GoogleTest commits. Native pipeline was not complete when this checkpoint was recorded; no unexecuted gate is credited as passing. Last recorded build output: `[34/44] Building C object _deps/pffft-build/CMakeFiles/PFFASTCONV.dir/src/pffastconv.c.o`. The minimal independent C++ program `int main() { return 0; }` compiled with address/undefined sanitizer exits 1 from a fatal LeakSanitizer ptrace restriction in this sandbox. This environmental blocker cannot establish native correctness; do not suppress leak detection, and rerun the complete official target on a compatible runner. The prior historical diagnostic results do not count as acceptance for this candidate.

**Android:** Official run `20261225T211359Z-531c9638` failed on Google Maven plugin resolution (`com.android.application:9.5.0`) before compiling project sources. Both the official plugin marker and AGP POM were retrieved via direct HTTP requests (HTTP 200); a standalone Java HTTPS probe through the configured network proxy timed out, and the Gradle retry also failed. ELF gate exited 2 because the APK was absent. This is evidence of a repository-access/build-environment impediment, not proof of Android source correctness. No APK was built or tested on a phone. No AGP/SDK pin changes.

## 3. Full Monte Carlo evaluation

Exact candidate; seed 20261225; 100 independently seeded trials per SNR, 7 SNRs, same seed sequence across SNRs for matched comparisons. 5 s sequence, 10 Hz keyframes, sensor (non-oracle) bootstrap with 0.4 s static interval, simulated clock offset 10 ms, known temperature, W=10, 8 visual points, LM maximum 4 iterations; Python 3.12.16, NumPy 2.3.5, SciPy 1.17.0. Seven processes each with one worker and single-threaded BLAS. The observer only persisted original evaluator results and delegated aggregation to the original repository function.

- Completed **700/700** trial pairs. SWF success 700/700; ESKF success 700/700; recorded failure categories: none.
- SWF 25896 marginalizations across 700 trials; 1 resets (not silently dropped). Per-SNR counts below.
- Scalar distance NEES 95% chi-square bounds [0.742219, 1.295612] for n=100. 14/14 estimator/SNR comparisons pass the existing rule. No calibration or acceptance-threshold adjustment.
- Statistical verdict **PASS** for this simulation configuration only. Not a physical-device claim, not a test of unknown-temperature or other configurations.

| SNR dB | SWF success | ESKF success | SWF RMSE/MAE/P95 (mm) | ESKF RMSE/MAE/P95 (mm) | SWF NEES | ESKF NEES | CRLB / gated ZZB / wide ZZB (mm) | SWF marginalizations | SWF resets |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| -5 | 100/100 | 100/100 | 14.09/10.30/29.81 | 14.81/10.99/34.33 | 0.799 (PASS) | 0.837 (PASS) | 86.67 / 137.47 / 1007.84 | 3700 | 0 |
| 0 | 100/100 | 100/100 | 11.02/8.51/22.04 | 11.56/8.93/24.37 | 0.816 (PASS) | 0.851 (PASS) | 48.74 / 67.16 / 839.68 | 3700 | 0 |
| 5 | 100/100 | 100/100 | 8.38/6.82/15.07 | 8.60/6.97/16.39 | 0.863 (PASS) | 0.860 (PASS) | 27.41 / 29.71 / 553.98 | 3696 | 1 |
| 10 | 100/100 | 100/100 | 6.44/5.27/12.83 | 6.67/5.48/13.15 | 0.912 (PASS) | 0.919 (PASS) | 15.41 / 15.41 / 193.54 | 3700 | 0 |
| 15 | 100/100 | 100/100 | 5.16/4.14/10.63 | 5.38/4.43/10.40 | 1.007 (PASS) | 1.033 (PASS) | 8.67 / 8.67 / 13.34 | 3700 | 0 |
| 20 | 100/100 | 100/100 | 4.06/3.21/8.26 | 4.34/3.52/9.31 | 1.057 (PASS) | 1.116 (PASS) | 4.87 / 4.87 / 4.87 | 3700 | 0 |
| 25 | 100/100 | 100/100 | 3.04/2.46/6.07 | 3.38/2.78/6.89 | 1.038 (PASS) | 1.133 (PASS) | 2.74 / 2.74 / 2.74 | 3700 | 0 |

SWF: empirical RMSE below acoustic-only CRLB in 6/7 levels, below gated ZZB in 6/7, below wide ZZB in 6/7. ESKF: empirical RMSE below acoustic-only CRLB in 6/7 levels, below gated ZZB in 6/7, below wide ZZB in 6/7. CRLB and ZZB here are acoustic-only standard-deviation references, not a bound for the fused VIO+acoustic posterior; a fused RMSE below an acoustic-only bound is not by itself a violation. These comparisons are reported rather than used as invented absolute thresholds.

[Per-trial results, provenance manifests, original per-level aggregated JSON, and resume script](evidence/module_c_acceptance_mc/). The aggregate JSON includes angle errors, outlier rates, NEES intervals, failure categories, and experiment metadata. These are simulated result summaries, not raw sensor measurements. All seven cached result aggregates were replayed through the original evaluator and compared byte-for-byte equal to the original live JSON reports (7/7).

## 4. Resume and next acceptance actions

1. Check out exact code SHA above on a clean compatible runner, with the pinned toolchain and Maven access. Run `python3 harness/runner.py doctor`, then `python3 harness/runner.py run python`, `python3 harness/runner.py run native_host`, and `python3 harness/runner.py run android` per harness. Archive fresh native/Android PASS evidence; fix substantive findings following Tier 2 plan and repeat affected gates. Do not disable leak checks or change dependency pins to force a pass.
2. If the code SHA changes, rerun the required gates and bind them to the new code SHA; do not turn historic diagnostics into a new PASS. Completed Monte Carlo results are tied to 39749a1c2dbbebf086b22b3f4625d4463780bc81.
3. Only after all required gates PASS, request the harness-mandated independent audit. Then Stage 4 Android integration, physical-device verification (audio callback time <25% frame budget, zero xruns, real-time rate and measurement accuracy per harness), and subsequent release approval. Do not merge main at this checkpoint.

For reproducible aggregation of the recorded trials (or resuming a genuinely incomplete future store), copy the evidence outside the exact clean checkout:
```bash
cp -r docs/evidence/module_c_acceptance_mc /tmp/module-c-acceptance-mc
git checkout --detach 39749a1c2dbbebf086b22b3f4625d4463780bc81
export PYTHONPATH="$PWD/research/src" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
for snr in -5 0 5 10 15 20 25; do
  python3 /tmp/module-c-acceptance-mc/observer_resume.py --snr "$snr" \
    --out-dir /tmp/module-c-acceptance-mc --sha 39749a1c2dbbebf086b22b3f4625d4463780bc81 &
done
wait
```

This checkpoint records acceptance work, not a release. No merge, independent audit or device acceptance performed.
