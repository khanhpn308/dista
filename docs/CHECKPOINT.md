# Dista — Module C CI acceptance checkpoint

## CURRENT STATUS — physical experiment FAIL (2026-12-26)

**NO-GO for closing the C+D integration branch as successful, for physical/Stage 4 acceptance, or for Release.** On the delivered Run #8 attempt 2 APK (source `d4dcb61bb9adfef92c50a2978102d76a0f99ec03`), the owner reported incorrect stationary measurements at 1.0, 1.5 and 2.0 m, all near 0.567 m. The initial 0.5 m result was a single near-reference observation, not proof of accuracy. The app's "Đo thành công" status and low estimator sigma do not establish physical correctness. Historical CI PASS remains valid only for automated gates; exploratory physical measurement **FAIL**, six-second end-to-end latency **FAIL**, formal physical/Stage 4 acceptance **BLOCKED**. Keep the branch open for targeted diagnosis; do not treat it as a validated baseline or proceed to performance-only optimization as if accuracy had passed. See the [latest device results](module_cd_device_experiment_report.md#owner-device-trials--physical-measurement-fail-2026-12-26) below; prior checkpoints are historical.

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


## Owner-approved expedited physical experimentation — 2026-12-26

Owner explicitly instructed to prioritize practical Android testing, defer further audit-edge-case remediation (R5-02 specifically deferred), and distinguish experimental APK from official release. Existing CI PASS and independent audit FAIL remain historical facts; no audit verdict is rewritten or P1 closure claimed. Full MC, Stage 4 completion, formal physical acceptance and Release APK remain unverified; do not merge or release. Raw recording lifecycle improvement (keep results; erase source audio after successful processing) is a future measurement-mode requirement, not implemented in the Logger.

### Installable diagnostic APK delivered
- **Actual CI build:** Run #5, candidate `fc0f5bd96a7251850593876df0538c385107eb3e`, [GitHub Actions ZIP](https://github.com/khanhpn308/dista/actions/runs/51920645762/artifacts/17901922934). APK SHA-256 `ce8d51393247ffc1709d35d6cc8d146f337a13d8c2cd14c2f439351cab2507f6`, size 40,259,532 bytes. ZIP hash matches earlier verified CI evidence.
- Extracted exact CI APK (no rebuild or duplicate workflow); independent APK ZIP integrity, Android debug v2 signature, 16 KB zip alignment and manifest checks PASS. Package `com.dista.logger`, v0.1.0, minSdk 28, arm64-v8a, compile/target 37. Local pinned doctor remains BLOCKED: `required executable not found in PATH: ruff`; no connected physical device in adb. This does not invalidate the already verified CI artifact.
- **Scope:** Existing Module D Logger can capture real sonar audio, camera frames and IMU for exploratory testing. Module C core was verified in CI but Android's `SessionCoordinator` does not consume Module A/B worker outputs into `SwfBackend`; live distance output NOT implemented. This APK is not a full Module C measurement app, and raw recordings are not automatically deleted. No new code, gate, pin, sanitizer or tolerance changes. No official Release.
- Next product step under owner-approved practical objective: bounded Stage 4 integration (separate PLAN; camera intrinsics / clock normalization and actual IMU samples; preserve complete preintegration transport and visual reference, single-consumer acoustic packet pairing, initialize using measured data, expose valid distance and explicit unavailable states; keep existing Logger as diagnostic). Verify build and meaningful integration tests before handing over experimental measurement APK. Do not introduce simulated readings or claim real-device validation without device evidence.

## Integrated C + D experimental measurement candidate — 2026-12-26

Owner rejected the prior logger-only APK and requested an integrated physical measurement app. [Bounded experiment plan](PLAN_module_cd_device_experiment.md). This change connects D's captured real WAV/anchors, camera luma/calibration and IMU through A/B into C's native SWF; the default Measure screen starts a 6-second capture, processes on-device after STOP, displays fused distance and estimated sigma only when a fresh accepted acoustic update and valid IMU support the result, or an explicit unavailable status. Logger remains optional. Measurement raw WAV/luma are deleted after saving the local summary; if summary persistence fails, raw data are retained and a warning shown. Not a live-streaming Stage 4 implementation or an official release.

- **Local diagnostic:** new C++ session translation unit syntax check and Android NDK arm64 JNI syntax check exited 0. A targeted ASan/UBSan integration test against matching existing native source objects reported 1/1 GTest assertions PASS (synthetic 1.5 m echo, fresh updates, missing-input rejection), but LeakSanitizer failed under ptrace at process teardown, so the local sanitizer gate remains BLOCKED. [Actual log](evidence/module_cd_local_integration_smoke.log). A silent-audio negative regression has also been added to this candidate; it awaits CI. No physical data or device acceptance claimed.
- **Android local build BLOCKED** by missing cached pinned AGP 9.5.0 while offline; no pins or gates changed. Full existing GitHub acceptance CI will run automatically for this source commit. Exact-SHA clean CI and verified new APK artifact are pending. The old Run #5 artifact is not the integrated measurement app and must not be supplied for this objective.
- **Historical audit verdict stays FAIL**; fresh full CI, independent audit/MC, formal Stage 4/device acceptance, and production GitHub Release remain outstanding. Owner prioritizes exploratory device experiment. No merge or release.

## Integrated C + D Run #6 terminal verification — 2026-12-26

[Run #6](https://github.com/khanhpn308/dista/actions/runs/51929747939) **FAIL** at Detekt on clean candidate `f1d9bc5265e84606cdba619f4e10e3e29b8722ee`. Android build and 16 KB packaging passed, but CI withheld the APK artifact. The two Detekt findings concern the session guard and the filename for `LoggerScreenActions`. See the [experiment report](module_cd_device_experiment_report.md) for exact evidence and the scoped Kotlin fix. Historical independent audit remains FAIL. Full MC, Stage 4, and physical acceptance remain pending.

## Integrated C + D Run #7 terminal verification — 2026-12-26

[Run #7](https://github.com/khanhpn308/dista/actions/runs/51932979622) **FAIL** at KtLint on clean candidate `7eb1380836f2cc42d76b2eb5d0e2d853f3dfeab2`. Detekt, the Android build, 16 KB alignment and all 159 tests passed. CI withheld the APK artifact. [Experiment report](module_cd_device_experiment_report.md).

## Integrated C + D Run #8 terminal verification — 2026-12-26

[Run #8](https://github.com/khanhpn308/dista/actions/runs/51945903474) **FAIL** on clean candidate `d4dcb61bb9adfef92c50a2978102d76a0f99ec03`. All six Android gates passed, including Detekt, KtLint, build and 16 KB alignment. The Module B Python golden-vector determinism test failed on a single SVD rotation value at the 14th decimal place. CI withheld the APK. [Experiment report and evidence](module_cd_device_experiment_report.md). Decide whether to authorize one unchanged rerun of the exact candidate or scope a Module B determinism correction separately.

## Run #8 attempt #2 terminal verification — 2026-12-26

**Automated CI PASS** on the unchanged exact clean candidate `d4dcb61bb9adfef92c50a2978102d76a0f99ec03`. [Run #8 attempt 2](https://github.com/khanhpn308/dista/actions/runs/51945903474/attempts/2), job 160628172134. All 13 gates, all 16 commands and all 159 tests passed (101 Python, 39 sanitized native, 12 golden, 7 JVM), zero failures/errors/skips. All 27 harness self-tests passed. [Raw result](evidence/module_cd_run_51945903474_attempt2_result.json). Attempt #1 failure remains historical; the unchanged rerun passed the previously failing SVD equality test. Root cause of the numerical variation remains unconfirmed.

- Evidence ZIP [17915285041](https://github.com/khanhpn308/dista/actions/runs/51945903474/artifacts/17915285041) SHA-256 `a622dc3e5f86a9d03fc69406b664322002f9da5894fc35835dfafa2007e24e2d`. APK ZIP [17914069147](https://github.com/khanhpn308/dista/actions/runs/51945903474/artifacts/17914069147) SHA-256 `a4a1d30a517e18dbac1a0db4afea24fe0e8d7bffb3950db816095c53d71335cc`. Both independently verified against metadata and job logs. Provenance run_attempt=2 and initial/final clean SHA confirmed.
- APK SHA-256 `611a651e4e2b28fe278db7c4af919e83ad8c0eb31b12f3c6d3c4ca1ca9508e0e`, size 48,287,696 bytes, matched CI hash file. APK ZIP integrity, debug v2 signature (Android Debug, one signer), zipalign -c -P 16 -v 4 and all native ELF LOAD alignments 0x4000 passed independently. Manifest: Dista Experimental, com.dista.logger, 0.1.0, minSdk 28, target 37, arm64-v8a; camera, microphone and high-sampling-rate sensors. 
- Exact source tree `afe794eb4f469c6c2c7560725720f217b9d553de` independently reconstructed. NativeSessionMeasurement and actual WAV/anchor/luma/frame/IMU input path, MeasureSession using SonarStreamProcessor, VioFrontend and SwfBackend, default Measure screen and 6-second capture confirmed. APK DEX contains NativeSessionMeasurement and JNI library exports its nativeMeasure symbol. Valid output requires a fresh accepted acoustic packet and valid IMU, or returns explicit failure. No physical accuracy measurement yet.
- Delivered experimental debug APK for owner device trial. Aim at wall, stay still at onset, start six-second measurement, move slowly, wait for STOP processing and compare to a tape measure. Historical audit FAIL retained. Full MC, formal Stage 4 and physical acceptance remain pending. No release publication or main merge.

## Owner device trial and new online deadline — 2026-12-26

- Owner-reported trial on the delivered Run #8 attempt 2 experimental APK (source SHA `d4dcb61bb9adfef92c50a2978102d76a0f99ec03`): stationary tripod, nominal reference wall distance 0.500 m, displayed 0.507 m (signed difference +0.007 m, 1.4%), estimated sigma 0.013 m, 11 accepted echoes, 81 IMU updates, 81 keyframes, 2,490 visual observations. Post-capture processing approximately 8 minutes (480 s), reported by owner; no instrumented timing trace. This single result is not a physical accuracy acceptance.
- **New mandatory product target:** six seconds total from START to fused result, with A+B+C processing online during Module D acquisition, result ready at session completion, no post-STOP batch processing or extra five-second computation budget. See [ADR-003](adr/ADR-003-six-second-online-measurement.md) and [experiment report](module_cd_device_experiment_report.md).
- Current APK does not meet the latency target. Online implementation and device timing acceptance are pending; the bottleneck has not been profiled. Next source work requires a bounded Tier 2 plan, prioritizing profiling, real online integration and experimental APK delivery. Historical audit FAIL, full MC, formal Stage 4 and physical acceptance remain outstanding. No new source candidate, CI rerun, main merge or release from this docs-only requirement update.

## Follow-up owner device trials — physical measurement FAIL — 2026-12-26

Same delivered Run #8 attempt 2 experimental APK, source SHA `d4dcb61bb9adfef92c50a2978102d76a0f99ec03`. Owner-reported reference distances, stationary phone and post-STOP processing times; displayed values/counters transcribed from supplied screenshots.

| Reference (m) | Displayed (m) | Signed error (m) | Absolute relative error | Estimated sigma (m) | Post-STOP time |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 0.500 | 0.507 | +0.007 | 1.40% | 0.013 | ~480 s |
| 1.000 | 0.570 | -0.430 | 43.00% | 0.003 | 333 s |
| 1.500 | 0.562 | -0.938 | 62.53% | 0.003 | 323 s |
| 2.000 | 0.568 | -1.432 | 71.60% | 0.003 | 220 s |

- **Exploratory physical FAIL:** across 1–2 m, actual references change by 1 m, but output spans only 0.008 m (mean 0.5667 m). The 0.5 m result alone cannot validate the measurement method. Internal sigma is not physical accuracy. All three new runs displayed success despite large errors. No claim of a confirmed root cause.
- **Next:** retain the existing branch/source and investigate the real acoustic measurement chain and A-to-C integration: direct-path/echo candidates and delay convention, bootstrap selection, gating/accepted candidate, SWF trajectory and final output. A fixed false echo or incorrect association is a hypothesis, not a finding. Reuse any authorized existing evidence if available; the owner reports earlier peak tests were good, but comparability with this APK/session has not been established. Do not repeat broad capture/audit cycles or change pins, gates, sanitizers or tolerances to hide failure. Targeted diagnostic scope before source changes; defer performance-only branch until accuracy is demonstrated.
- **Latency FAIL:** retain ADR-003 target of 6 s total. No instrumented profiling of the reported delays. Historical automated CI PASS (13 gates/16 commands/159 tests), historical audit FAIL, full MC pending and formal physical/Stage 4 acceptance BLOCKED are separate. No new APK, release, merge or CI run from this documentation update.

Detailed [device report](module_cd_device_experiment_report.md#owner-device-trials--physical-measurement-fail-2026-12-26).

## Targeted diagnostics approved — 2026-12-26

The owner confirmed that Measure no longer keeps raw WAV/luma after computing and requested an accessible separate export directory (not Android/data). [Diagnostic plan](PLAN_module_cd_diagnostics.md): instrument existing sonar candidates/direct-path, bootstrap, accepted acoustic association, keyframe fused output and native stage timings; export a small derived CSV to `Download/Dista-Diagnostics/`, preserve existing raw cleanup. No estimator math, pin, gate, sanitizer or tolerance change. Android 10+ uses MediaStore Downloads; Android 9 needs legacy storage permission restricted to API 28. The new candidate is diagnostic only, not an accuracy fix. Local changed-source clang-format/KtLint and Detekt light checks completed; the local native configure did not complete dependency population, so full build/test verification is pending on the existing CI. A single targeted stationary 1.5 m follow-up CSV is intended after a verified diagnostic APK. Historical Run #8 CI PASS, physical FAIL, latency FAIL, historical audit FAIL and formal physical/Stage 4 BLOCKED remain unchanged. No release/main merge.

## Handoff local — ưu tiên build trực tiếp, 2026-12-26

Owner explicitly requests to skip waiting for CI and continue with the local agent. See [HANDOFF_module_cd_diagnostics.md](HANDOFF_module_cd_diagnostics.md). Diagnostic candidate `38c6fc7fe1bdae000b9c71d53d36a78cf9f4836c` (tree `5c44b22474746226d2eee806c86e706356c0bab4`) is committed. Run #9 [51968150899](https://github.com/khanhpn308/dista/actions/runs/51968150899) was in progress with no artifacts at handoff. Local cloud source tree independently matched; pinned Android plugin/dependency downloads were unblocked, but owner takeover stopped assembleDebug before compilation/packaging (exit 130), **no new APK delivered**. Existing monitoring paused to avoid competing changes; leave the existing run alone and do not open another. Local agent should immediately use the pinned Gradle wrapper `:app:assembleDebug`, check the actual APK signature/alignment/hash and record results. Diagnostic APK only; no CI wait, no new audit, no algorithm/pin/tolerance changes. Physical and latency FAIL, historical audit FAIL, full MC pending, formal Stage 4 and physical acceptance BLOCKED remain. No release or main merge.
