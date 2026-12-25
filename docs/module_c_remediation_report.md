# Module C — ingress/recovery and sensor-bootstrap evaluation

**Date:** 2026-12-26 (Asia/Saigon)
**Risk:** Tier 2; scope approved by owner; feature branch only.
**Governance status:** FAIL / BLOCKED — not release-ready, no independent audit or merge.

- Branch: `feat/module-c-swf-backend`
- Base SHA: `bfb01b2e6c926b08d61412741849ca79e08425f9`
- Code candidate SHA: `5d972c5c64ddff8fefd5803846744b88a485d918`
- Candidate source tree: `a9a62a1594aeccbb1e10d3c2d777ee5c08ef722e`
- Local experimental code SHA: `a6f8a90a86748ca3041b40ba040951934a5b351d`. Its complete Git tree hash was verified identical to the GitHub code candidate. Exact-SHA harness Python run used the clean GitHub candidate; local experimental results retain the actual local SHA, not a rewritten SHA.
- Approved acceptance criteria and rollback: [PLAN_module_c_remediation.md](PLAN_module_c_remediation.md).

## 1. Changes

### AC-01/02: ingress and transactional failure recovery

Python and C++ reject non-increasing frame IDs or boottime timestamps before changing the accepted graph, including reuse of IDs already marginalized. Negative initial IDs/timestamps and acoustic timestamps, invalid durations and non-finite valid IMU preintegration values are rejected. C++ also checks predicted state/covariance and final estimate validity. Python restores a deep snapshot on exceptions and re-raises. C++ uses a preallocated persistent-state checkpoint and restores on a failed processing/reset return; internal reset shares the enclosing transaction. The checkpoint includes window, links, FEJ, priors, covariance, last estimate, clock/plane and health counters. No fusion factor equations, golden vectors, harness profile or test thresholds were changed.

New Python regression cases cover five rejected ID/time inputs, old-ID reuse after marginalization, injected failure **after** Schur marginalization followed by successful retry vs control, sensor-bootstrap independence from corrupted truth, and actual marginalization in a short Monte Carlo run (9 tests total). The C++ regression exercises duplicate/out-of-order ingress, invalid IMU values, overflow prediction failure, recovery and old-ID reuse after marginalization. Native late-failure fault injection and on-device memory/latency measurements remain outstanding; preallocation is a design choice, not a measured real-time guarantee.

### AC-03/04: evaluation without oracle bootstrap

Sensor mode now defaults to a 0.4 s stationary IMU acquisition followed by a smoothly ramped excited trajectory. Both SWF and ESKF use the same initial estimate derived from measured IMU/sonar, not truth pose/plane/clock; measured gyro enters each frame and preintegration uses a zero bias linearization reference. Simulated true clock offset is 10 ms, initial estimate is 0. Nonzero simulated IMU biases and measurement noise are retained. Explicit `oracle` mode is diagnostic only. Ground truth is used for generation and final error calculation.

Duration defaults to 5 s, 10 Hz, W=10, 8 visual points and 4 LM iterations; the former 0.8 s experiment could not exercise W=10 marginalization. Seed, config, software versions, failure counts, marginalizations/resets, final-distance RMSE/MAE/P95, plane-normal error, outlier rate and scalar distance NEES with chi-square consistency bounds are reported. The CRLB/ZZB here are **single acoustic-delay** reference bounds, not a bound for fused multi-sensor distance estimation. Results are simulated, not real-device calibration; known temperature is the tested scenario. A complete test of unknown temperature, full gauge-invariant state NEES, multiple independent scenarios and hardware is not implied.

## 2. Automated verification / baseline

- Baseline Python on `bfb01b2`: 86 passed, 1 failed.
- Candidate Python harness run `20261225T181240Z-eb2010ff`, initial and final SHA `5d972c5c64ddff8fefd5803846744b88a485d918`, both clean: overall **FAIL**.
- `format_lint` **PASS** (Ruff format & lint); `typecheck` **FAIL** (four pre-existing mypy diagnostics); `unit_test` **FAIL** (95 passed, 1 failed, zero skipped).
- Same baseline/candidate failure: `research/tests/test_module_b.py::test_module_b_golden_vector_determinism_and_size` (exact JSON comparison at line 1157; numerical last-bit differences).
- Same four baseline/candidate mypy diagnostics: `so3.py:230` (arg-type), `vio_frontend.py:209` (arg-type), `export_module_b_golden.py:81` (no-any-return), `adaptive_eskf.py:156` (assignment).
- Additional targeted Python regressions: **PASS 9/9** (local tree-equivalent candidate).
- Harness and hook self-tests: **PASS 27/27** (local tree-equivalent candidate).
- Native formatting check from harness script: **PASS**, 40 C/C++ files (local tree-equivalent candidate).
- `doctor`: **BLOCKED**, Android SDK not present at `/home/agent/Android/Sdk`; Android gates and full CI cannot be signed off.
- Independent audit: **BLOCKED**, as required by `AGENTS.md`: ALL automated gates must pass first. No PR shipped, no merge, no force-push, no gate weakening.

Environment: Python 3.12.16, NumPy 2.3.5, SciPy 1.17.0, Ruff 0.17.8, mypy 2.5.0, pytest 9.2.0, GCC 14.2.0, CMake 4.5.1, Ninja 1.13.2, clang-format/tidy 23.1.8; Android SDK unavailable. Treat baseline errors as observed in this toolchain, not proof of an upstream bug on every version.

- Native official ASan/UBSan build command: **BLOCKED** in this environment: GCC `cc1plus` was killed during `swf_backend.cpp` compilation under parallel load. No official GTest/golden verdict. The separate lower-optimization diagnostic build succeeded: ASan/UBSan retained, with `-O0 -g0` on only the three translation units `swf_backend.cpp`, `core_tests.cpp`, and `golden_tests.cpp`; other objects used RelWithDebInfo. This is not the configured official gate. See native diagnostic evidence below.

### Native diagnostic evidence (not the official gate)

[Native diagnostic summary and golden GTest JSON](evidence/module_c_native_diagnostic_20261226.json) are from the clean local code SHA with tree identical to the GitHub code candidate.

- Diagnostic build: succeeded with ASan/UBSan retained.
- Diagnostic core GTest: 34 completed cases passed, zero observed test failures, including `RejectNonMonotonicIngressAndRetainLastEstimate` and `ModuleC_ZeroHeapAllocationHotLoop`. The long W=10 latency benchmark (35th test) was interrupted at cutoff (exit 130). No on-device latency or complete sanitizer verdict is claimed.
- Diagnostic golden GTest: 12/12 assertions/tests passed, including all five Module C golden tests. The executable subsequently returned nonzero because LeakSanitizer reported a fatal error in the sandbox (ptrace incompatibility); leak detection was not disabled. Native sanitizer/golden gate remains BLOCKED.
- Repository clang-tidy script: 15 translation units started with warnings and no reported compiler errors at cutoff; interrupted in the final translation unit at cutoff (exit 130). Static-analysis gate remains BLOCKED. No warning filters or gate thresholds were changed.

## 3. Monte Carlo evidence

### Exact-candidate smoke — functional PASS, statistical BLOCKED

[All seven machine-readable smoke reports](evidence/module_c_smoke_snr_20261226.json) and [individual +10 dB report](evidence/module_c_smoke_20261226.json) are bound to clean candidate SHA `5d972c5c64ddff8fefd5803846744b88a485d918`, seed 20261225, sensor bootstrap, known temperature, n=1 at each SNR.

| SNR (dB) | SWF/ESKF success | SWF RMSE (mm) | ESKF RMSE (mm) | Acoustic CRLB / gated ZZB / wide ZZB (mm) | SWF NEES | ESKF NEES | Margins / resets |
|---:|:---:|---:|---:|---:|---:|---:|---:|
| -5 | 1/1 · 1/1 | 1.472 | 1.514 | 86.668 / 136.215 / 1007.840 | 0.010 | 0.010 | 37 / 0 |
| 0 | 1/1 · 1/1 | 4.493 | 2.797 | 48.737 / 66.581 / 839.677 | 0.147 | 0.055 | 37 / 0 |
| 5 | 1/1 · 1/1 | 4.493 | 2.536 | 27.407 / 29.428 / 553.976 | 0.253 | 0.078 | 37 / 0 |
| 10 | 1/1 · 1/1 | 4.688 | 3.477 | 15.412 / 15.412 / 193.539 | 0.467 | 0.251 | 37 / 0 |
| 15 | 1/1 · 1/1 | 4.622 | 4.373 | 8.667 / 8.667 / 13.338 | 0.787 | 0.690 | 37 / 0 |
| 20 | 1/1 · 1/1 | 3.558 | 3.844 | 4.874 / 4.874 / 4.874 | 0.813 | 0.917 | 37 / 0 |
| 25 | 1/1 · 1/1 | 2.426 | 3.126 | 2.741 / 2.741 / 2.741 | 0.669 | 1.012 | 37 / 0 |


Seven of seven paired trials succeeded, zero recorded failures, 259 SWF marginalizations, zero resets. The per-point statistical verdict remains BLOCKED at n=1. The exact JSON retains all MAE, P95, angle, outlier and NEES confidence interval values. Do not infer statistical consistency, an RMSE curve or superiority from these individual trials.

### Full 100 trials/SNR

**BLOCKED (incomplete/cancelled):** seven parallel single-worker processes were launched for 100 trials per SNR on the clean local tree-equivalent SHA. After approximately 13 minutes without any completed 100-trial report, they were interrupted to preserve the handoff and avoid an open-ended run in this environment. There is no durable intermediate trial count: the evaluator writes summary JSON only on completing a level. The seven exact-candidate smoke reports above are separate runs, not a replacement for the 700-trial acceptance sweep.

Re-run on a fully provisioned Linux workstation from the code candidate or current branch (docs-only follow-up):

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
for snr in -5 0 5 10 15 20 25; do
  PYTHONPATH=research/src python3 -m dista_research.swf_eval --trials 100 --seed 20261225 \
    --duration 5 --bootstrap sensor --clock-offset 0.01 --workers 1 --snr "$snr" \
    --out-json "/tmp/module-c-mc-${snr}.json"
done
```

## 4. Next gates

1. Complete the 700-trial sweep and record observed metrics/NEES failures without retuning. Since the seven jobs use the same master seed, trial seeds are independent within each SNR but common across SNR levels.
2. Investigate Module B deterministic JSON baseline and the four existing mypy diagnostics separately; compare with the repository's intended dependencies. Do not skip tests or update golden references merely to clear a failure.
3. Run the unmodified native host harness on a sufficiently provisioned machine, including sanitizer GTest and golden equivalence; retest rollback after late C++ solver failure and validate no runtime heap allocation, memory footprint and latency.
4. Install pinned Android SDK/NDK and run clean-tree full CI. Only if all gates PASS, request a fresh independent read-only audit on the exact code SHA, then device/log validation and owner-controlled PR.
