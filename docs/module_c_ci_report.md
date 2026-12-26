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
| [#2](https://github.com/khanhpn308/dista/actions/runs/51889540629) | `4820fe032376dc04da1a69b54bd374a9f0e1b41a` | IN PROGRESS: checkout, wrapper validation, host + Android SDK setup, self-tests and doctor passed; full CI runner executing | No final gate evidence yet |

Run #1 root-cause remediation: resolve sdkmanager executable from the configured Android SDK root (latest, versioned, legacy); fail explicitly if absent. Four fixture checks passed (each path and missing-tool case). YAML, Bash and inline Python compile checked. New CI candidate `4820fe0` triggered fresh run #2, where SDK setup and full doctor passed. No project SDK version or harness logic changed.

## Current decision

**BLOCKED / NO-GO pending completion and inspection of all required gates.** The earlier exact product-code candidate `39749a1` has Python 97/97 and Monte Carlo 700/700 (14/14 NEES) evidence; those results remain historical rather than freshly attributed to the new CI SHA. Native/Android final result on the new CI candidate is not yet known. No independent audit, Stage 4 implementation, device acceptance, publish/release/tag or merge. Resume by checking run #2, downloading actual evidence and recording gate verdicts; fix real defects via the approved plan before proceeding. No premature APK release.
