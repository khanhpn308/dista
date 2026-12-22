---
name: verify-gates
description: >-
  Execute Dista's deterministic stage-aware verification gates via harness/runner.py, validate
  nonzero test counts, ASan/UBSan, golden equivalence, and 16 KB alignment BEFORE independent audit.
---
# verify-gates

Run this skill **BEFORE** `independent-audit` on every Tier 1 and Tier 2 change so reviewers never waste cycles on broken builds, lint issues, or failing unit tests.

## Procedure
1. **Confirm Clean Candidate SHA:**
   - Check `git status --short` and `git rev-parse HEAD`. Commit coherent increments before running final verification (a dirty tree automatically results in `BLOCKED`).
2. **Verify Environment:**
   - Run `python3 harness/runner.py doctor`. Resolve any toolchain drift or missing tool before continuing; never fake or bypass `doctor`.
3. **Run Applicable Stage Gates:**
   - Python Stage 1/3: `python3 harness/runner.py run python`
   - Native C++17 Host + ASan/UBSan + Golden: `python3 harness/runner.py run native_host`
   - Android Build/Lint/Detekt/JVM/16KB: `python3 harness/runner.py run android`
   - Full Enabled CI Matrix: `python3 harness/runner.py run ci`
4. **Inspect Evidence (`harness/out/<run-id>/result.json` & raw logs):**
   - Confirm `status == "PASS"` and verify the parsed `test_summary` shows `tests_run > 0`, `failures == 0`, `errors == 0`, and zero unauthorized skips.
   - Check compiler warnings and `clang-tidy` / `detekt` / `ruff` / `mypy` output directly—zero new warnings allowed.
5. **Heavy / Hardware Verification (when required by Tier 2):**
   - Run Monte-Carlo CRLB/ZZB/NEES checks (`dista-math-sim`) or physical Android device tests (`dista-sensor-device-eval` + [DEVICE.md](../../../harness/templates/DEVICE.md)).
6. **Produce Verification Evidence:**
   - Fill [TEST.md](../../../harness/templates/TEST.md) mapping each `AC-01...` to actual command, exit code, test count, and log path for the exact `HEAD` SHA.
   - If any gate is `FAIL` or `BLOCKED`, fix root cause on a new commit and re-run. Never label missing/skipped checks `PASS`.
