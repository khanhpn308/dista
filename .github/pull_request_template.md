## Summary & Scope
- **Risk Tier:** Tier 0 / Tier 1 / Tier 2
- **Issue / Spec Ref:** Closes #N (if applicable) | `docs/spec/dista_proposal.md` §...
- **Candidate SHA:**
- **Approved Plan:**
- **Change Summary & Non-Goals:**
- **Risks & Rollback:**

## Verification & Audit Evidence (Verify-First)
| Gate | Result | Executed Tests / Command / Artifact |
|---|---|---|
| `doctor` (toolchain & catalog check) | BLOCKED | |
| Python (`ruff` / `mypy` / `pytest`) | N/A or BLOCKED | |
| Native Host (`clang-format` / `clang-tidy` / ASan+UBSan / Golden) | N/A or BLOCKED | |
| Android (`assembleDebug` / `lint` / `detekt` / `jvm_test` / `16KB ELF`) | N/A or BLOCKED | |
| Independent Read-Only Subagent Audit (Tier 2, exact SHA) | N/A or BLOCKED | |
| Physical Device / Monte-Carlo Evidence (if applicable) | N/A or BLOCKED | |

- **Acceptance Criteria Traceability (`AC-01...`):**
- **Audit Findings & Dispositions:**
- [ ] Clean diff; no secrets, raw sensor recordings, or unrelated changes
- [ ] All automated checks green on current `HEAD` SHA
- [ ] All `N/A` entries justified; zero blocking `FAIL`/`BLOCKED` items
