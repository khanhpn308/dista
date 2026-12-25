# Dista — Work-in-Progress Checkpoint & Workstation Handoff

- **Checkpoint Date:** 2026-12-26 (Asia/Saigon)
- **Active Branch:** `feat/module-c-swf-backend`
- **Branch base:** `main` at `f92612a`; pre-remediation branch HEAD `bfb01b2e6c926b08d61412741849ca79e08425f9`
- **Remediation code SHA:** `5d972c5c64ddff8fefd5803846744b88a485d918` (tree `a9a62a1594aeccbb1e10d3c2d777ee5c08ef722e`)
- **Risk Tier:** 2; owner-approved items 1–2; WIP feature branch only.
- **Verification verdict:** **FAIL** (Python required gates); **BLOCKED** (native/Android/full Monte Carlo/independent audit).
- **Release/Audit:** NOT APPROVED; no PR shipment, no merge to main, no independent audit executed.
- **Plan:** [PLAN_module_c_remediation.md](PLAN_module_c_remediation.md)
- **Detailed report:** [module_c_remediation_report.md](module_c_remediation_report.md)
- **Previous Module A checkpoint:** [historical snapshot at pre-remediation SHA](https://github.com/khanhpn308/dista/blob/bfb01b2e6c926b08d61412741849ca79e08425f9/docs/CHECKPOINT.md). Prior Module A/B/D history and evidence remain in their implementation reports; do not treat their historical audit as an audit of Module C.

## 1. Current Module C status

| Track | Verdict | Evidence / remaining work |
|---|---|---|
| AC-01 — keyframe ingress | Implemented; Python regression PASS | Reject duplicate/backward IDs and timestamps, including repeats after margin; reject invalid IMU values. New native ingress regression PASS in lower-optimization diagnostic ASan/UBSan build; official native gate BLOCKED. |
| AC-02 — transactional recovery | Implemented; Python regression PASS | Snapshot/rollback; injected Python post-marginalization exception + retry equals control. Native rollback regression PASS in diagnostic build; official sanitizer verification OPEN. |
| AC-03 — non-oracle evaluation | PASS (targeted) | Sensor bootstrap, measured gyro, estimated/calibrated reference, zero initial clock; truth corruption regression. |
| AC-04 — 700-trial Monte Carlo | BLOCKED | Exact candidate: 7/7 SNR smoke cases paired success, 259 margins, 0 resets; 100 × 7 sweep interrupted without a completed level. |
| AC-05 — harness and audit | FAIL / BLOCKED | Python exact SHA 95 passed, 1 failed (baseline 86 pass, same 1 fail); 4 pre-existing mypy errors; format PASS. Native 40 files format PASS, official build killed; diagnostic 34 core tests + 12 golden tests passed before LSan/unfinished benchmark blockers. Android SDK missing; audit forbidden until gates pass. |

## 2. Evidence

- Python candidate harness run `20261225T181240Z-eb2010ff`, clean exact SHA above, status FAIL: `format_lint` PASS; `typecheck` FAIL; `unit_test` FAIL. Golden test `test_module_b_golden_vector_determinism_and_size` and four mypy diagnostics reproduce on baseline.
- New Python regressions: 9/9 passed. Harness/hook self-tests: 27/27 passed.
- [All seven exact-candidate smoke reports](evidence/module_c_smoke_snr_20261226.json): seed 20261225, 5 s, 10 Hz, W=10, known temp, sensor bootstrap, n=1 at each SNR. Both estimators 7/7 success, 259 SWF margins, zero resets. Full 700-trial sweep BLOCKED (interrupted after ~13 minutes, no completed SNR summary). n=1 is NOT statistical evidence.
- Native official sanitizer build blocked by compiler `Killed`; C++ format PASS, 40 files. [Diagnostic evidence](evidence/module_c_native_diagnostic_20261226.json): lower-opt ASan/UBSan build succeeded; core GTest 34 completed PASS, W=10 latency benchmark incomplete; golden 12/12 passed but LSan environment fatal (nonzero exit). Benchmark and clang-tidy interrupted at cutoff (exit 130), no full PASS.
- Android `doctor` BLOCKED: missing Android SDK. Independent audit BLOCKED by harness contract.

## 3. Handoff (next session)

```bash
git clone https://github.com/khanhpn308/dista.git
cd dista
git checkout feat/module-c-swf-backend
git pull --ff-only
bash scripts/setup_linux.sh
source ~/.bashrc
source .venv/bin/activate
python3 harness/runner.py doctor
python3 -m unittest discover -s harness/tests -v
python3 harness/runner.py run python
python3 harness/runner.py run native_host
python3 harness/runner.py run android
python3 harness/runner.py run ci
```

1. Reproduce the seven 100-trial SNR runs using exact commands/config in the report; append real JSON evidence and statistical verdicts (SWF/ESKF NEES, RMSE/MAE/P95, CRLB/ZZB, margins/failures). Never label n<100 a statistical PASS.
2. Resolve baseline golden exact-float and mypy issues on intended toolchain without weakening any gate. Re-run full native and Android validation.
3. When all automated gates PASS on a clean code SHA, perform independent read-only audit bound to that exact SHA. Re-audit after any source edit. No merge without owner decision.
4. Validate on real synchronized sensor logs and hardware only after required prior gates. Retain previous release/hardware evidence outside current verdict.

**Handoff prompt:** Đọc `AGENTS.md`, `docs/CHECKPOINT.md`, plan và Module C report. Tiếp tục Tier 2: hoàn tất MC 100 trials/SNR ở 7 mức, xử lý baseline/gates, chạy clean-tree CI, rồi mới independent audit. Không đổi ngưỡng, không bỏ test, không tự merge.

**Rollback:** Revert the feature-branch code commit (and associated checkpoint/report follow-up as appropriate), not a force-push. Never commit `harness/out/`, raw recordings, or secrets.
