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


## Run #3 terminal result — 2026-12-26 13:40:59 ICT

**FAIL** on exact clean source candidate `5ed5eb28a4faf6c00197e598bdf56b906af28b94`. [Run #3](https://github.com/khanhpn308/dista/actions/runs/51908427237), job 160487855907, attempt 1. Verified actual [artifact](https://github.com/khanhpn308/dista/actions/runs/51908427237/artifacts/17896814720) ZIP SHA-256 `95b1f4b016c8ae3ddefc898420469f069e0162db7bee7f0679e6e262468ea642` matches GitHub metadata; raw [result.json](evidence/module_c_ci_run_51908427237_result.json) and [verification / warning diff / actual log excerpts](evidence/module_c_ci_run_51908427237.json). Both initial/final SHA exact and clean, pinned profile SHA matches, all 13 gate definitions and 16 commands match Run #2. Full doctor and 27 harness self-tests PASS.

| Stage | Gate status | Actual executed tests |
| --- | --- | --- |
| Python | 2/3 PASS; format_lint FAIL (ruff format exit 1; ruff check PASS) | 101/101 |
| Native host | 4/4 PASS (ASan/UBSan ON, static analysis exited 0) | 38/38 native + 12/12 golden |
| Android | 6/6 PASS including build and 16KB alignment | 7/7 JVM |
| Total | **12/13 PASS, 15/16 commands exit 0** | **158/158, 0 failures/errors/skips** |

Raw pytest/JVM JUnit XML and GTest JSON counts independently cross-checked. Actual native regression assertions for replay, disconnected distance, ESKF invalid ingress, zero allocation hot loop all PASS. No sanitizer error in successful native process. Ruff format reports exactly two files: `research/src/dista_research/adaptive_eskf.py` and `research/tests/test_module_c_remediation.py`. Root cause: formatting only, not failing numerical tests. Artifact post-PASS APK hash/upload steps skipped because full runner FAILED; no new verified diagnostic APK artifact.

Clang-tidy 1,407 warning lines vs 1,401 in Run #2; normalized multiset strips runner prefix and line/column (preserves message/check), 15 unmatched additions and 9 unmatched removals. Some are changed existing diagnostics (WorkspaceState padding 67→58 bytes; required sanitizer ABI symbol replacement); other additions are actionable in covariance helper/test fixture/event positive control. GCC OmpPath warning remains one line, Android build/detekt log warning-line counts zero. Do not regard exit 0 as warning-clean. Material warning remediation and fresh comparison mandatory; no suppression or waiver. The normalization is message-based, not a proof of semantic equivalence of all warning sites.

**Next:** bounded cycle 2 under owner-approved plan: apply exact Ruff diff, address actionable new warning diagnostics without modifying math, gates, pins, sanitizer, or acceptance criteria, then rerun full CI on a new exact clean source candidate. Fresh independent audit remains BLOCKED; 700-trial MC, Stage 4 and physical acceptance remain BLOCKED. No main merge or Release APK.


## Cycle 2 implementation — 2026-12-26

The owner requested checking CI and performing the next step. This is the bounded second remediation cycle permitted by the approved Tier 2 plan, restricted to the concrete Run #3 formatting failure and actionable warning additions in F-03–F-05. No new math, gate, pin, ABI, dependency, tolerance, sensor policy, or Android integration edits.

- Applied the exact two Ruff-format suggestions from Run #3; Python AST equality verified before/after both formatting-only changes.
- Direct Eigen public Core include and const eigensolver for reported include/const diagnostics; no covariance equation or numeric threshold changed.
- Function-scoped atomic allocation event counter; RAII positive-control allocation through std::make_unique, still measured by the actual sanitizer malloc event hook. Retain positive-control assertion and accepted SWF/ESKF hot-loop updates. Required sanitizer ABI symbol remains the direct counterpart of the baseline reserved-identifier diagnostic (no suppression).
- Noncopyable/nonmovable temp-path RAII with successful-create guard; ifstream checked reads and same WAV assertions; const declarations in new test cases.
- Existing WorkspaceState padding diagnostic changed from 67 to 58 bytes; no unrelated data-layout reordering. Actual final normalized warning comparison is still required, not a warning waiver.

Local staging commit `8a62231741f56b06d4ffde8dd995b0a017a45fea` (four source/test files, baseline blob identity verified against Run #3 candidate). Local compileall and diff check PASS; repeat Python direct probe and one-trial MC smoke exit 0 (not full pytest/MC); ASan callback positive-control probe printed hooks=1 before=0 after=1, process exit 1 due local LeakSanitizer/ptrace limitation, not official gate PASS. Local pinned doctor BLOCKED missing ruff. Incremental native build/verification pending at submission. CI remains mandatory for exact candidate.

**Status: BLOCKED pending fresh full unchanged CI; do not declare audit PASS.** If second remediation CI fails or new material warnings remain, report actual evidence and stop for bounded next-plan approval per approved two-cycle limit. If all gates and warning checks PASS, fresh independent audit on exact clean SHA, full 700-trial MC, then Stage 4 and physical acceptance. No Release APK or main merge.


## Exact cycle 2 candidate and CI Run #4

- Source candidate: `35ecfa4e74fc1177c3064701b6b1fb2212e936f7`.
- [Run #4 (51913977820)](https://github.com/khanhpn308/dista/actions/runs/51913977820) — observed `queued`; no terminal conclusion.
- **BLOCKED pending fresh terminal evidence.** Historical Run #3 remains FAIL (12/13 gates; 158/158 test assertions); new candidate not yet verified. Docs-only checkpoint follow-up; no duplicate CI. Fresh independent audit, MC, Stage 4 and physical / Release remain BLOCKED.
