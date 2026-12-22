---
name: plan-task
description: >-
  Classify a Dista task into Risk Tier 0/1/2, inspect repository baseline and proposal equations,
  and draft an approved PLAN.md with testable acceptance criteria before editing code.
---
# plan-task

Use before starting any Tier 1 or Tier 2 feature, bug fix, or algorithm port.

## Procedure
1. **Classify Risk Tier** (see `AGENTS.md`):
   - **Tier 0:** Docs, comments, minor one-off scripts → skip formal `PLAN.md`, run fast lint/test only.
   - **Tier 1:** Standard Python simulation modules, Kotlin UI, non-RT utilities → concise plan with ACs.
   - **Tier 2:** Oboe RT callback, JNI boundary, Camera2/IMU timestamp sync, SWF/Jacobian/Schur/FEJ math, build/CI/harness policy → full `PLAN.md` + owner approval required before editing code.
2. **Ground in Actual Repo & Spec:**
   - Inspect `git status`, active branch, `harness/profile.json`, and relevant modules.
   - For algorithmic work, cite exact section numbers and equations from [dista_proposal.md](../../../docs/spec/dista_proposal.md) and [ADR-001](../../../docs/adr/ADR-001-architecture-and-clock-sync.md).
3. **Capture Clean Baseline (Read-Only):**
   - Run `python3 harness/runner.py doctor` and the relevant stage check without modifying product code. Record pre-existing failures or `BLOCKED` states verbatim.
4. **Draft Bounded Plan** using [PLAN.md](../../../harness/templates/PLAN.md):
   - Define scope, explicit non-goals, files/targets touched, layer-boundary compliance, thread/clock ownership, risks/rollback, and numbered criteria `AC-01...` mapped 1:1 to executable tests (including finite-diff / golden-vector / device tests where applicable).
   - Separate verified facts from assumptions. Ask before changing dependencies, ABIs, `minSdk`, or mathematical formulations.
5. **Approval Gate:**
   - For Tier 2, stop and obtain explicit owner approval before any source edit. Verdict stays `BLOCKED` until approved.
