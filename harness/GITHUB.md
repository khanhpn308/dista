# Solo GitHub Governance (Dista)

Configured for **1 solo human maintainer + Antigravity agents** without multi-person approval deadlocks.

## Branch & Commit Discipline
- Protected branch: `main`. Never force-push or push directly to remote `main` on Tier 1/2 work (enforced locally by `.agents/hooks.json` `pre_command_guard.py`).
- Branch naming: `feat/<slug>`, `fix/<slug>`, `refactor/<slug>`, `chore/<slug>` (include issue `#N` when tracked by an issue).
- Conventional commits: `type(scope): concise description` (e.g. `feat(swf): implement Schur FEJ marginalization`).
- Agents **never** run `gh pr merge` or `gh pr review --approve`.

## Recommended Solo GitHub Ruleset on `main`
Configure under *GitHub Settings → Rules → Rulesets*:
- **Restrict deletions** and **Block force pushes**: ON.
- **Require a pull request before merging**: ON, with **Required approvals = 0** (because GitHub forbids self-approving your own PR in a solo repository; you act as reviewer and click Merge directly after verifying CI & audit reports).
- **Require status checks to pass before merging**: ON — select the active parallel jobs from `.github/workflows/ci.yml` (`python-quality`, `native-host-asan`, `android-quality`) once activated.
- **Prefer Squash Merge** for a clean linear history on `main`.
- **Security:** Least-privilege `permissions: { contents: read }`, all Actions pinned to full 40-char commit SHAs, no `pull_request_target`, no raw recordings or secrets in artifacts.
