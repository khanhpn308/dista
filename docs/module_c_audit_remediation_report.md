# Module C audit remediation — cycle 1 implementation

Date: 2026-12-26 (Asia/Saigon). Owner approved concrete Tier 2 [plan](PLAN_module_c_audit_remediation.md). Parent feature head verified before edit: `eb369992a847067e2a3e993387236770be2682c2`. Previous audited candidate `4820fe032376dc04da1a69b54bd374a9f0e1b41a` had 13/13 CI PASS, independent audit FAIL. This is a new candidate, not a closure or release verdict.

| Finding | Implemented change | Verification status |
| --- | --- | --- |
| F-01 P1 | SWF + adaptive ESKF separate last-seen sonar watermark from last accepted echo; reject repeat/backward packets including previously rejected packets; preserve watermark through partial resets and SWF transactional rollback. Other valid sensor factors continue when stale sonar is absent. | Python probe and provisional native regression assertions passed; exact-CI pending |
| F-02 P1 | Preserve disconnected/global-only FEJ prior once through old and second-new margin; derive distance validity from projection into discarded information nullspace using existing eigen truncation scale. Explicit distance_valid; last valid finite distance and sigma held if available and marked invalid/stale. No arbitrary variance floor or gauge information. Evaluation rejects invalid final outputs and counts unobservable frame updates for completed trials. | Python both policies/dropout/recovery probe; earlier native dropout/recovery and golden assertions passed; final additional native second-new test pending. |
| F-03 P2 | Replace net allocated bytes with sanitizer malloc-event callback and real malloc/free positive control. Require accepted sonar and visual updates, advanced timestamps. | Earlier local native assertions passed zero allocation events; LSan runtime blocked. |
| F-04 P2 | Checked nonnegative int64 timestamps, safe rounded increments, finite symmetric PSD covariance ingress and zero-duration validation; retain state on invalid prediction/init. | Python probe and provisional native assertions; additional preintegration regression pending. |
| F-05 P3 | WAV fixture uses temporary-path and FILE RAII, checked reads; replaced function-pointer deleter with lambda to avoid local compiler attribute warning. | Earlier WAV assertions passed; final build/static analysis pending. |

Python/C++ corresponding public distance-valid flag; unchanged golden numeric values, four new expected flags (false on unobservable golden states). Golden vector regeneration compared at unchanged tolerances. No Android/JNI Stage 4 integration, no CI changes, no pin/tolerance/sanitizer changes. Local staging worktree clean commit `1ba2a746bed41a8b13bd71f5ae983cef3ce6b45a`, based on product commit `39749a1c2dbbebf086b22b3f4625d4463780bc81`; remote candidate uses latest verified feature head as direct parent, preserving workflow and prior docs. Local source blob hashes verified against uploaded Git blobs.

## Diagnostics, not formal gate verdict

See [selected actual outputs](evidence/module_c_audit_remediation_cycle1_20261226.md).
- Harness self-tests 27/27; doctor BLOCKED missing pinned ruff; full pinned lint/typecheck/pytest/Android not run here.
- Local ASan/UBSan enabled native build succeeded (44/44) before final bounded refinements; targeted GTest 14/14 assertions and golden 12/12 assertions, both exit 1 due local LSan ptrace restriction. No sanitizer disabled. Final incremental native build not yet verified.
- Python direct diagnostic assertions and one-trial MC smoke passed, rerun on final local staging revision; not pytest, not 700-trial acceptance.
- All current formal gates remain BLOCKED pending exact clean candidate CI. Actual warning baseline comparison and new independent audit required. No claim that all bugs are closed.

## Resume
1. Verify actual exact-SHA full CI result.json, clean SHA, all enabled gates, nonzero counts, no unauthorized skipped tests, actual logs/artifacts/warnings.
2. Only after all PASS, fresh independent audit; resolve any remaining material findings under approved bounded plan.
3. Full seven SNR × 100 seeded trials at unchanged thresholds and report actual failures/dropout; then Stage 4 and physical device acceptance. No main merge or GitHub Release APK before complete process.


## Exact remediation CI candidate / run

- Candidate: `5ed5eb28a4faf6c00197e598bdf56b906af28b94` (source and remediation report commit).
- [GitHub Actions Run #3 (51908427237)](https://github.com/khanhpn308/dista/actions/runs/51908427237) — observed `in_progress`, no conclusion at checkpoint update.
- Pending terminal verification; do not infer PASS. This follow-up is docs-only, with no new source candidate or duplicate job.
