---
name: independent-audit
description: >-
  Perform an independent read-only audit of a verified commit SHA using a fresh read-only subagent
  to catch coding slop, mathematical/Jacobian bugs, RT audio hazards, JNI leaks, and regressions.
---
# independent-audit

Use on **Tier 2** tasks (and major Tier 1 milestones) **ONLY AFTER `verify-gates` returns `PASS`** on a clean candidate commit SHA.

## Mandatory Independence Protocol
- The implementing agent **MUST NOT** self-approve its own diff as an independent audit.
- Launch a fresh **`research` subagent** (read-only sandbox, zero prior implementation context) via `invoke_subagent` with Role `"Independent Code & Math Auditor"`.
- Pass ONLY:
  1. Base SHA and exact candidate `HEAD` SHA (`git diff <base>...<head>`).
  2. Approved `PLAN.md` (with `AC-01...`), `TEST.md` verification output, and relevant `docs/spec/dista_proposal.md` section numbers.
  3. Reference checklist: [audit_checklist.md](./references/audit_checklist.md).

## Auditor Procedure
1. Inspect the complete diff (`base...head`), including tests, CMake/Gradle build files, and harness configs.
2. Execute the 5 audit lenses in [audit_checklist.md](./references/audit_checklist.md):
   - **Correctness & Spec-to-Code Math Fidelity** (signs, manifold $\boxplus$, Jacobians, FEJ nullspace, units).
   - **Real-Time & Concurrency Safety** (Oboe callback reachable call graph, ring-buffer discipline, `CLOCK_BOOTTIME` sync, Camera2 `Image.close()`).
   - **Memory, Ownership & JNI Security** (bounds, refs, exceptions, `native-core/` boundary purity).
   - **Anti-Slop & Maintainability** (dead code, over-abstraction, magic numbers, swallowed errors, weak assertions/fake mocks).
   - **Acceptance Traceability** (every `AC-01...` backed by meaningful non-trivial tests).
3. Record every finding in [AUDIT.md](../../../harness/templates/AUDIT.md) with severity (`P0` critical, `P1` high, `P2` medium, `P3` minor), `file:line`, concrete failure scenario, evidence, and actionable remediation.
4. **Verdict Gate:**
   - Any `P0` or `P1` → `FAIL` (blocking). Return to implementation, fix root cause, re-run `verify-gates`, and launch a **new** independent audit on the new SHA.
   - `P2` blocks unless the owner explicitly documents risk acceptance and follow-up.
   - After two unsuccessful remediation cycles, stop and report blocker + alternatives to the owner.
