# Dista — Engineering Harness Contract (`AGENTS.md`)

Dista measures wall distance on Android by fusing **Active Acoustic Sonar (Oboe)**, **Optical Flow (Camera2 + IC-KLT)**, and **IMU Preintegration ($SO(3)$)** inside a **Sliding-Window Factor Graph (SWF + Schur FEJ)**.

Canonical technical specification: [docs/spec/dista_proposal.md](docs/spec/dista_proposal.md) and [docs/adr/ADR-001-architecture-and-clock-sync.md](docs/adr/ADR-001-architecture-and-clock-sync.md).

## Monorepo Architecture & Hard Boundaries
- `research/` — Python 3.12+ Stage 1 & 3 simulation, SWF/ESKF reference, CRLB/ZZB/NEES validation, and `golden_vectors/`.
- `native-core/` — Pure C++17 DSP, KLT, IMU, and SWF library + Linux host GoogleTest/ASan/UBSan + golden-vector equivalence. **MUST NOT `#include <android/...>`, `<jni.h>`, or `<oboe/...>`.**
- `android/` — Stage 2 Logger APK and Stage 4 Real-Time APK (Oboe Prefab AAR `c++_shared`, `minSdk = 28`, ABI `arm64-v8a`, `CLOCK_BOOTTIME` unified timebase, Camera2 + `SensorManager` + pure Jetpack Compose UI).
- `harness/` — Stage-aware verification runner, tool profiles, hook guards, and report templates.

## Risk Tiers & Workflow Order
Classify every task before editing code (automated verification ALWAYS precedes audit):
- **Tier 0** (Docs, comments, small analysis scripts): Direct edit → fast lint/test → commit.
- **Tier 1** (Standard Python sim features, Kotlin UI, non-RT utilities): Short plan → implement + tests → `verify-gates` → diff self-check → commit/PR.
- **Tier 2** (Oboe RT callback, JNI boundary, Camera2/IMU timestamp sync, SWF/Jacobian/Schur/FEJ math, build/CI/harness policy): Approved `PLAN.md` → branch → implement + tests → **1. `verify-gates` (ALL PASS)** → **2. `independent-audit` (fresh read-only subagent on exact SHA)** → **3. Heavy/device verification if applicable** → `ship-pr`.

## 5 Inviolable Principles
1. **Spec-to-Code Fidelity:** Never silently approximate, simplify, or invent equations that diverge from `docs/spec/dista_proposal.md` without an explicit ADR.
2. **Evidence Over Claims:** Every verification or audit verdict is `PASS`, `FAIL`, or `BLOCKED` tied to an exact clean `git HEAD` SHA. Zero executed tests, missing tools, or unconfigured stages are `BLOCKED`, never `PASS`.
3. **No Coding Slop:** Minimal, idiomatic changes; zero dead code, speculative abstractions, swallowed exceptions, warning suppressions, or weakened gates.
4. **Deterministic Enforcement:** Respect `.agents/hooks.json` guards and run the same commands locally and in CI via `python3 harness/runner.py`.
5. **Solo Owner Authority:** Never commit directly to `main` on Tier 1/2 work, never force-push/reset-hard, never auto-merge PRs, and never commit secrets or raw sensor recordings.

## Key Commands
```bash
python3 -m unittest discover -s harness/tests -v   # Harness & hook self-tests
python3 harness/runner.py doctor                   # Verify active stage toolchains
python3 harness/runner.py run python               # Stage 1/3 Python quality & tests
python3 harness/runner.py run native_host          # Pure C++17 format/tidy/GTest/ASan/golden
python3 harness/runner.py run android              # Android build/lint/detekt/JVM/16KB check
python3 harness/runner.py run ci                   # Run all enabled stages
```

## Entry Points
- `harness/README.md` — Harness usage and stage activation guide.
- `harness/profile.json` — Pinned toolchain versions and stage commands.
- `harness/QUALITY_GATES.md` — Gate definitions, test-count rules, and numeric acceptance criteria.
- `harness/SOURCES.md` — Authoritative technical references and pinned upstream skills.
- `.agents/rules/` — Scoped invariants (`always_on` + `glob`); `.agents/skills/` — Runbooks.
