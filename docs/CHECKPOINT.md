# Dista — Module C CI acceptance checkpoint

- Updated: 2026-12-26 (Asia/Saigon)
- Branch: `feat/module-c-swf-backend`
- Verified exact clean CI candidate: `4820fe032376dc04da1a69b54bd374a9f0e1b41a` (CI-only remediation; previous product code candidate `39749a1c2dbbebf086b22b3f4625d4463780bc81`)
- Owner-approved [CI plan](PLAN_module_c_ci_acceptance.md) · [CI terminal report](module_c_ci_report.md)
- [Run #1](https://github.com/khanhpn308/dista/actions/runs/51889351228) failed at SDK setup; fixed path resolution; [Run #2](https://github.com/khanhpn308/dista/actions/runs/51889540629) **completed SUCCESS** at 2026-12-26 10:39:59 ICT.
- [Raw result](evidence/module_c_ci_run_51889540629_result.json) · [Verified evidence](evidence/module_c_ci_run_51889540629.json)
- Overall **BLOCKED / NO-GO for Release**. The historical exact CI candidate passed automated gates but failed independent audit; a new remediation candidate is submitted for fresh full CI. Stage 4 and physical acceptance outstanding.

| Gate | Status |
| --- | --- |
| GitHub Actions / SDK / host / full doctor | PASS |
| Harness self-tests | 27/27 PASS |
| Python | 3/3 gates PASS, 97/97 tests |
| Native | 4/4 gates PASS, 35/35 ASan/UBSan and 12/12 golden tests |
| Android | 6/6 gates PASS, 7/7 JVM tests; 16KB alignment PASS |
| Combined automated CI | 13/13 PASS, 16/16 commands exit 0, 151/151 executed, 0 failures/errors/skipped |
| Monte Carlo | Historical exact product-code PASS (700/700, 14/14 NEES); not re-run |
| Independent audit | **FAIL** on exact tested SHA — 2 P1, 2 P2, 1 P3; [audit report](module_c_independent_audit.md) |
| Stage 4 | BLOCKED |
| Physical device / GitHub Release | BLOCKED — no publish/tag/merge |

The diagnostic [debug APK artifact](https://github.com/khanhpn308/dista/actions/runs/51889540629/artifacts/17890106978) exists and its SHA-256 is independently verified, not a release and not Stage 4 acceptance. Clang-tidy has 1,401 actual warning lines (1,399 unique, zero diagnostic errors), with no complete prior comparable baseline; one GCC array-bounds warning also retained. Auditor reviewed OmpPath and high-signal warnings; no demonstrated OOB from these diagnostics and no blanket waiver. Do not equate successful exit with warning-free code.

Independent read-only audit completed after all gates PASS. F-01 duplicate/backward sonar measurement replay (SWF + ESKF), F-02 lost global-only prior and false zero distance sigma under missing sensor factors, both reproduced on unchanged Python code and local sanitized C++ diagnostic. F-03 zero-allocation test inadequacy, F-04 ESKF timestamp/covariance ingress guards, F-05 fixture cleanup. [Probes and warnings](evidence/module_c_audit_probes_20261226.md). Local doctor BLOCKED (missing ruff); local native diagnostic exited 1 due LSan/ptrace, not a fresh gate PASS.

## Remediation cycle 1 — 2026-12-26

Owner explicitly approved the [Tier 2 plan](PLAN_module_c_audit_remediation.md). F-01 through F-05 addressed in candidate in this commit; not yet independently accepted. [Remediation report](module_c_audit_remediation_report.md) · [Local diagnostic evidence](evidence/module_c_audit_remediation_cycle1_20261226.md).

**Fresh CI: BLOCKED pending actual terminal evidence.** The historical table above does not apply to the new source candidate. Local harness doctor BLOCKED missing pinned ruff; provisional native tests passed assertions but process exit 1 due LSan/ptrace. Keep sanitizer on. Later exact-SHA result update must verify clean provenance, all gates, nonzero counts, skip and warning comparison. Then fresh independent audit, 700-trial MC at unchanged criteria, Stage 4 and physical acceptance. No gate weakening, sanitizer disablement, pin change, main merge, or premature release.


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
