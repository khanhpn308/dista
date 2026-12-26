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
