---
name: ship-pr
description: >-
  Prepare a solo-owner GitHub pull request with complete SHA-bound verification evidence,
  independent audit summary, and clean diff inspection. Never auto-merges.
---
# ship-pr

Use when preparing a Tier 1 or Tier 2 branch for owner review and merge on GitHub.

## Procedure
1. **Verify Readiness Preconditions:**
   - Working tree is completely clean (`git status --short` empty).
   - `verify-gates` is `PASS` for the exact current `HEAD` SHA (`harness/out/<run-id>/result.json`).
   - For Tier 2: `independent-audit` is `PASS` for the **exact same** `HEAD` SHA with zero unresolved `P0`/`P1` findings.
   - If audio/sensor/device performance was affected, physical device evidence ([DEVICE.md](../../../harness/templates/DEVICE.md)) is attached or explicitly marked `BLOCKED`/deferred with owner consent.
2. **Final Diff & Secret Hygiene Audit:**
   - Run `git diff --check origin/main...HEAD` and inspect `git diff --stat origin/main...HEAD`.
   - Confirm zero secrets, raw sensor recordings, `local.properties`, `harness/out/` logs, or unrelated changes.
3. **Push & Open/Update PR (Only with Owner Authorization):**
   - Push the dedicated feature branch (`git push -u origin HEAD`; never force-push, never push to `main`).
   - Populate the PR body following `.github/pull_request_template.md`: exact candidate SHA, Risk Tier, links to `PLAN.md` / `TEST.md` / `AUDIT.md`, exact gate verdicts and test counts, residual risks, and rollback steps.
4. **Check GitHub CI:**
   - Inspect `gh pr checks` to confirm all required parallel CI jobs (`python-quality`, `native-host-asan`, `android-quality` as enabled) are green on the current `HEAD` SHA.
5. **Hand Off to Solo Owner:**
   - Summarize PR URL, SHA, gate verdicts, and any residual risks. **Never approve or merge the PR.**
