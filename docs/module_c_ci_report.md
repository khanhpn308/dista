# Module C CI activation and remediation report

Date 2026-12-26, Asia/Saigon. Owner explicitly authorized feature-branch-only CI activation. Branch `feat/module-c-swf-backend`, approved [CI plan](PLAN_module_c_ci_acceptance.md).

## CI implementation

- `.github/workflows/module-c-acceptance.yml` activated exclusively for pushes to the feature branch (docs-only commits excluded). A single ubuntu-24.04 job provisions all enabled toolchains because harness doctor checks the entire active profile. All third-party Action refs pinned to full SHAs verified from official upstream repositories. Read-only contents permission, no persisted checkout credentials, no release automation or main/PR trigger.
- Host version pins are the previously validated versions; SDK packages are obtained from `harness/runner.py sdk-packages`, Gradle wrapper validated, no product code/profile/dependency pin or gate changes. C++ compile parallelism limited to one process to avoid memory exhaustion.
- Evidence uploads even on failure; a **diagnostic debug APK artifact** may be uploaded only after all enabled gates PASS, exact clean SHA, nonzero test reports, APK existence and SHA-256. It is not a Release or physical-device acceptance.

## Run history

| Run | Candidate SHA | Observed status | Evidence |
| --- | --- | --- | --- |
| [#1](https://github.com/khanhpn308/dista/actions/runs/51889351228) | `46a31d5f30092b14b2e23eb17748f0c789aa3e3f` | FAIL during SDK setup: `sdkmanager: command not found`, exit 127; no gate executions | [JSON](evidence/module_c_ci_run_51889351228.json); [artifact](https://github.com/khanhpn308/dista/actions/runs/51889351228/artifacts/17889246400) |
| [#2](https://github.com/khanhpn308/dista/actions/runs/51889540629) | `4820fe032376dc04da1a69b54bd374a9f0e1b41a` | **PASS** — full CI runner completed 2026-12-26 10:39:59 ICT; 13/13 enabled gates, 16/16 commands, 151/151 executed tests, 0 failures/errors/skips | [raw result](evidence/module_c_ci_run_51889540629_result.json); [verified evidence](evidence/module_c_ci_run_51889540629.json) |

Run #1 root-cause remediation: resolve sdkmanager executable from the configured Android SDK root (latest, versioned, legacy); fail explicitly if absent. Four fixture checks passed (each path and missing-tool case). YAML, Bash and inline Python compile checked. New CI candidate `4820fe0` triggered fresh run #2, where SDK setup and full doctor passed. No project SDK version or harness logic changed.

## Run #2 terminal verification — 2026-12-26

GitHub job 160427487524 reports success; harness run `20261226T032035Z-ee5ebb96` completed at 03:39:59 UTC (10:39:59 ICT). Downloaded both artifacts and independently matched ZIP SHA-256 to GitHub metadata. Verified actual `result.json`: target ci; initial and final Git SHA both `4820fe032376dc04da1a69b54bd374a9f0e1b41a`, dirty=false, empty porcelain; profile SHA-256 matches exact repository profile. All 13 enabled gate keys and 16 command arguments match profile; all commands exit 0. Raw JUnit XML and GoogleTest JSON cross-checked against each reported test count.

| Stage | Gate results | Actual executed tests |
| --- | --- | --- |
| Python | format_lint, typecheck, unit_test: PASS (3/3) | 97/97 |
| Native host | format, host_test_asan, static_analysis, math_equivalence: PASS (4/4) | 35/35 native ASan/UBSan + 12/12 golden |
| Android | build, android_lint, kotlin_static, jvm_test, elf_16kb, security: PASS (6/6) | 7/7 JVM |
| Total | **13/13 PASS, 16/16 commands exit 0** | **151/151, 0 failures/errors/skipped** |

Harness/hook self-tests: 27/27; full doctor PASS (pinned toolchain verified). Native CMake configured with DISTA_ENABLE_SANITIZERS=ON; host and golden logs showed no ASan/LSan/UBSan error matching inspected patterns. All four arm64-v8a shared libraries and APK zip alignment passed 16KB check. Android release-variant Gradle tasks marked SKIPPED are not skipped required debug unit tests; JUnit evidence has zero skipped tests. Optional connected instrumentation and physical tests were not executed and are not implied by this PASS.

**Warnings retained:** clang-tidy exited 0, but 1,401 diagnostic warning lines (1,399 unique, zero diagnostic error lines; mostly bounds-access guidelines and include-cleaner), plus one GCC array-bounds warning in std::sort for OmpPath. No complete comparable earlier clang-tidy baseline exists, so do not claim warning-free code or verified zero new warnings. The compare from prior product candidate `39749a1` to `4820fe0` contains only docs and CI workflow changes; no product implementation modified. Independent auditor must inspect these warnings and determine safety/relevance before acceptance; no suppressed or weakened gates. Host sanitized W=10 latency median 734.917 ms and P95 750.234 ms are not physical-device performance results.

Artifact evidence (not release):
- [Harness evidence ZIP](https://github.com/khanhpn308/dista/actions/runs/51889540629/artifacts/17889887602), SHA-256 verified `2639aadcdaacb35c1c342183af3336ac0983aa8dbad534680cc86a89d43f7534`, expires 2027-01-09.
- [Diagnostic debug APK ZIP](https://github.com/khanhpn308/dista/actions/runs/51889540629/artifacts/17890106978), SHA-256 verified `49c55d895e83bebc00b203eaf7b534cf5d8dc5a7abd573f4d1bed78d699f17cc`, expires 2027-01-02. APK itself independently hashed `ff2a2b6bf7c2aeef3db8946c37d4d4cdb4d6ee8074f04d2b630a07e08a40bdec`, matches runner hash file. This is a diagnostic artifact, not Stage 4 or GitHub Release.
- [Raw harness result](evidence/module_c_ci_run_51889540629_result.json), [selected verification evidence including file hashes and actual log excerpts](evidence/module_c_ci_run_51889540629.json).

## Current decision

**Automated gate verification: PASS on exact clean CI candidate `4820fe032376dc04da1a69b54bd374a9f0e1b41a`. Overall release/device acceptance: BLOCKED / NO-GO.** Earlier Monte Carlo 700/700 (14/14 NEES) belongs to exact product SHA `39749a1` and remains historical evidence, not a new run at the CI candidate. The branch's checkpoint-only follow-up is docs-only and does not invalidate tested code; do not bind CI PASS to the later docs SHA.

Next at time of Run #2 terminal verification: independent read-only audit of exact CI SHA per `AGENTS.md` and approved Tier 2 plan. No release, tag, main merge, code edits, pin changes, or duplicate CI run performed in that terminal result update.

## Independent audit follow-up — 2026-12-26

**FAIL on exact candidate `4820fe032376dc04da1a69b54bd374a9f0e1b41a`**, despite the preserved automated CI PASS above. Independent reader identified 2 P1, 2 P2 and 1 P3. P1 duplicate/backward acoustic data replay and P1 lost global-only FEJ prior / false zero distance uncertainty independently reproduced, confirmed by separate coordinator probes in Python and local C++ diagnosis (ASan/UBSan retained, LSan ptrace exit 1; not new CI evidence). [Full independent audit](module_c_independent_audit.md) · [Selected diagnostics](evidence/module_c_audit_probes_20261226.md) · [Cycle 1 remediation plan](PLAN_module_c_audit_remediation.md). No waiver. Tier 2 concrete plan approval pending before source changes; no new candidate/run yet. Stage 4 and device/Release remain BLOCKED.


## Remediation cycle 1 — pending fresh CI

The owner approved the concrete Tier 2 remediation plan. A new product candidate is prepared to address F-01–F-05 on the same feature branch; the previous CI PASS and audit FAIL above remain historical, not a new CI result. [Cycle 1 report](module_c_audit_remediation_report.md) · [Local diagnostics](evidence/module_c_audit_remediation_cycle1_20261226.md). Full unchanged CI must run on the new clean exact SHA; verdict **BLOCKED** until terminal result, logs, artifacts and warning comparison are verified. No independent audit, heavy MC, Stage 4 or release authorization inferred from this implementation.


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


## Run #4 terminal verification — 2026-12-26 14:32:53 ICT

**Automated CI: PASS on exact clean source candidate `35ecfa4e74fc1177c3064701b6b1fb2212e936f7`. Overall verify-gates acceptance: FAIL at AC-AUD-06 (one genuine new static-analysis warning); independent audit BLOCKED.** [Run #4](https://github.com/khanhpn308/dista/actions/runs/51913977820), job 160505488565, attempt 1. Downloaded [harness ZIP](https://github.com/khanhpn308/dista/actions/runs/51913977820/artifacts/17899875963) and [diagnostic APK ZIP](https://github.com/khanhpn308/dista/actions/runs/51913977820/artifacts/17898884964); both actual SHA-256 match GitHub artifact metadata. [Raw result](evidence/module_c_ci_run_51913977820_result.json) and [verification details/warning diff](evidence/module_c_ci_run_51913977820.json).

- Harness result initial/final clean SHA exact, profile hash identical to Run #2/#3, 13 enabled gates and 16 commands identical; every command exit 0. Hosted full doctor and 27/27 harness self-tests PASS.
- Python 3/3 gates, 101/101 pytest (Ruff 32 files already formatted, lint PASS, mypy 26 source files).
- Native 4/4 gates, 38/38 ASan/UBSan tests, 12/12 golden, clang-tidy exit 0. Actual regression tests F-01–F-05 pass including accepted hot-loop zero allocation assertion.
- Android 6/6 gates, 7/7 JVM tests, APK and all four arm64 shared libs 16 KB alignment PASS. **158/158 executed tests, 0 failures/errors/skipped.** Cross-checked raw JUnit XML and GTest JSON. No connected device or Stage 4 acceptance.
- Diagnostic APK SHA-256 `31d2369722fb9226838ae6bfeca34c89fb6a33c14352a921d90d52e88101683a`, independently verified against artifact hash file. Not a GitHub Release.
- Actual clang-tidy warning lines: Run #2 = 1,401; Run #3 = 1,407; Run #4 = 1,388. Normalized multiset (strip runner workspace prefix and line:column); Run #4 vs #2: 3 additions / 16 removals; vs #3: 1 addition / 20 removals. All previous actionable additions addressed except the following newly emitted const diagnostic. Two unmatched baseline-message changes: existing WorkspaceState padding diagnostic improves 67→58 bytes, sanitizer runtime ABI reserved-identifier warning changed from old allocator symbol to required malloc event hook. No suppression, no blanket warning waiver. GCC OmpPath warning identical in all three runs, retained.

### Blocking condition: AC-AUD-06 zero new warnings

Actual clang-tidy output:
```
native-core/tests/core_tests.cpp:2637:3: warning: variable 'allocation_events' of type 'std::atomic<std::size_t> &' (aka 'std::atomic<unsigned long> &') can be declared 'const' [misc-const-correctness]
  auto& allocation_events = AllocationEvents();
```

This is a minor test-code const-correctness diagnostic (not an observed mathematical, allocation or runtime failure). The reference is read-only in the test; the callback keeps its separate mutable atomic access. Nonetheless it is a genuine new warning under the approved zero-new-warning rule, not validly waived by CI exit 0. `verify-gates` requires zero new warnings before `independent-audit`, and AC-AUD-06 explicitly requires no new warnings. Prior plan limits two unsuccessful remediation cycles. **Stop; no fresh formal audit, no MC, no Stage 4 or device acceptance, no source modification or Run #5 launched.**

Proposed next bounded remediation, **requires explicit owner approval to extend the two-cycle limit**: change only the local test reference from `auto& allocation_events = AllocationEvents();` to `const auto& allocation_events = AllocationEvents();` (no mutation of the actual callback counter, no change to the positive-control/accepted-allocation assertions). Verify clean diff and re-run the complete unchanged CI on new exact SHA; compare raw warnings to Run #2/#4. Only if all gate and warning criteria PASS, invoke a fresh independent read-only auditor; then full 700 trial MC, Stage 4, physical device acceptance. No pin, sanitizer, tolerance, gate change, main merge or Release APK.


## Approved one-line warning remediation extension — 2026-12-26

The owner approved the bounded extension in [plan](PLAN_module_c_audit_remediation.md). The only source edit is `auto& allocation_events = AllocationEvents();` → `const auto& allocation_events = AllocationEvents();` in `native-core/tests/core_tests.cpp`. The source diff is exactly one line; the actual atomic counter and callbacks, test assertions, estimator math, pins, workflow, harness and sanitizer configuration are unchanged. Previous Run #4 automated CI PASS remains historical; new clean candidate verification BLOCKED until the full unchanged CI artifact and normalized warning comparison are verified. If successful, proceed to fresh independent audit; otherwise stop under this extension. No Stage 4, physical or APK release acceptance granted.


## Exact approved extension CI Run #5

- Source candidate: `fc0f5bd96a7251850593876df0538c385107eb3e`; exactly one source line changed, owner-approved documentation included.
- [Run #5 (51920645762)](https://github.com/khanhpn308/dista/actions/runs/51920645762) — observed `queued`; terminal evidence pending. **Overall verify-gates BLOCKED** for this candidate pending exact clean SHA, full test and normalized warning evidence. Audit, full MC, Stage 4 and physical / Release still gated. This follow-up is docs-only, not a duplicate job.


## Run #5 terminal verification — 2026-12-26 15:36:47 ICT

**Automated CI and verify-gates: PASS** on exact clean source candidate `fc0f5bd96a7251850593876df0538c385107eb3e`. [Run #5](https://github.com/khanhpn308/dista/actions/runs/51920645762), job 160526820063, attempt 1. [Raw result](evidence/module_c_ci_run_51920645762_result.json) · [verified evidence / normalized warnings](evidence/module_c_ci_run_51920645762.json).

- Actual [evidence ZIP](https://github.com/khanhpn308/dista/actions/runs/51920645762/artifacts/17901793447) SHA-256 `0c4633be474326f474083654d40e2ac7c954dd587306ae57252c1f8dc2b78c65`; [diagnostic APK ZIP](https://github.com/khanhpn308/dista/actions/runs/51920645762/artifacts/17901922934) SHA-256 `116802c6e217599aee7666d805cd7e4232116a24dd742ebb2cf345796656841e`, both independently verified against GitHub metadata. APK SHA-256 `ce8d51393247ffc1709d35d6cc8d146f337a13d8c2cd14c2f439351cab2507f6` matches artifact hash file. This is diagnostic, not Stage 4 acceptance or a GitHub Release.
- Full pinned doctor and 27/27 harness self-tests PASS. Initial/final Git SHA exact, dirty=false, profile hash equal across Runs #2–5, all 13 gate definitions and 16 commands unchanged, all exit 0. Raw JUnit XML/GTest JSON counts cross-checked, zero failures/errors/skips.

| Stage | Gate status | Tests executed |
| --- | --- | --- |
| Python | 3/3 PASS | 101/101 |
| Native | 4/4 PASS, ASan/UBSan ON | 38/38 native + 12/12 golden |
| Android | 6/6 PASS, 16 KB alignment PASS | 7/7 JVM |
| Total | **13/13 PASS, 16/16 exit 0** | **158/158** |

Warning comparison (workspace prefix and line/column stripped; exact diagnostic/message/check multiset): 1,401 → 1,407 → 1,388 → **1,387**. Compared with Run #4, 0 unmatched additions, one removed (local allocation-event const-correctness); compared with Run #3, zero unmatched additions, 20 removed. Compared with Run #2, two unmatched messages are the documented inherited WorkspaceState padding change (67→58 bytes; existing check) and sanitizer ABI reserved-identifier replacement (same existing diagnostic class, required libasan hook). 16 removed. No genuine new warning, no warning suppression; retained GCC OmpPath baseline. AC-AUD-06 PASS.

**Fresh independent audit underway**, exact original commit objects and complete tree/blobs materialized and SHA-verified from GitHub REST (base `4820fe032376dc04da1a69b54bd374a9f0e1b41a`, tree `25a373935df065016da1f42f7774db50b3420b85`, 212 blobs; candidate tree `9a3c13762e35fe3d2d9b88a274fd4c15914fed7c`, 225 blobs; clean detached shallow worktrees). GitHub compare asserts base ancestor (ahead 10, behind 0); full direct tree diff available. The final one-line edit is not a substitute for the complete F-01–F-05 independent audit. Audit verdict pending, MC and Stage 4/physical/release BLOCKED. No source edit or new CI run from this docs-only update.


## Run #5 fresh independent audit terminal — 2026-12-26

**CI verify-gates PASS; independent audit FAIL** on exact clean source `fc0f5bd96a7251850593876df0538c385107eb3e`. Separate fresh reviewer completed full F-01–F-05 audit, not a review of the final const line only. [AUDIT report](module_c_independent_audit_run5.md) · [actual counterexample probes](evidence/module_c_audit_run5_probes_20261226.md). 1 P1 / 3 P2 confirmed, no P0 observed, no risk acceptance. Coordinator independently reproduced the Python symptoms on exact clean candidate. Native equivalents for F-04 statically reviewed only.

| Finding | Severity | Status |
|---|---|---|
| R5-01 | P1 | Bootstrap sonar replay creates duplicate independent acoustic factor (F-01) |
| R5-02 | P2 | Python SWF out-of-int64 timestamp poisons replay watermark (F-01) |
| R5-03 | P2 | Mixed-scale negative distance covariance accepted, sigma zero (F-04) |
| R5-04 | P2 | Nonfinite derived distance variance triggers failed initialization after committing state (F-04) |

AC-AUD-01/04/07 FAIL; AC-AUD-02/03/05 PASS in reviewed/tested scope; AC-AUD-06 PASS. **Full 700-trial MC BLOCKED; Stage 4, physical acceptance and Release APK BLOCKED.** Previous const-only extension completed; no further source correction authorized. Stop under approved limits, request owner approval for bounded Tier 2 corrective plan for R5-01–04 with atomicity/negative-variance/clock/replay regressions, unchanged full CI and fresh independent audit. No new source changes, no job duplicate or dispatch, no pin/gate/sanitizer/tolerance change, no main merge or Release. Diagnostic CI APK is not release approval.
