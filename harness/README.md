# Dista Engineering Harness v0.2

Deterministic, stage-aware verification harness for the **Dista** monorepo (`research/` Python, `native-core/` pure C++17, `android/` Kotlin + Compose + Oboe + Camera2 + IMU).

## Key Capabilities
1. **Stage-Aware Gates (`harness/profile.json`):** Enable stages incrementally (`python` → `native_host` → `android`) without breaking or bypassing gates for unbuilt stages.
2. **Enforced Nonzero Test Counts:** Parses fresh JUnit XML (`pytest`, Gradle JUnit) and GoogleTest JSON reports; automatically returns `BLOCKED` if zero tests ran, reports are stale, or unauthorized skips appear.
3. **Antigravity Runtime Guards (`.agents/hooks.json`):**
   - `PreToolUse` (`harness/hooks/pre_command_guard.py`) blocks destructive Git commands, force pushes, remote `main` pushes, and PR auto-merges.
   - `PostToolUse` (`harness/hooks/post_edit_check.py`) flags `native-core/` Android include leaks, RT-unsafe calls in audio files, and `ruff` lint errors immediately after edits.
4. **Verify-First Workflow & Solo Governance:** Automated verification ALWAYS runs before Independent Read-Only Subagent Audit (`independent-audit` skill).

## Commands (Linux / WSL)
```bash
# Run harness & hook self-tests
python3 -m unittest discover -s harness/tests -v

# Verify all installed Linux toolchains (even before stages are enabled)
python3 harness/runner.py doctor --env

# Verify active stages + Android catalog drift checks
python3 harness/runner.py doctor

# Run stage gates (requires clean committed git HEAD for PASS)
python3 harness/runner.py run python
python3 harness/runner.py run native_host
python3 harness/runner.py run android
python3 harness/runner.py run ci
```

## Activating Each Stage
- **Stage 1 (`research/`):** Scaffold `research/pyproject.toml`, `research/src/`, `research/tests/` → set `stages.python.enabled = true` in `harness/profile.json` → commit → run `python3 harness/runner.py run python`.
- **Stage 2/4 Native (`native-core/`):** Scaffold `native-core/CMakeLists.txt` with GoogleTest + ASan/UBSan + golden tests → set `stages.native_host.enabled = true` → run `python3 harness/runner.py run native_host`.
- **Stage 2/4 Android (`android/`):** Scaffold `android/` on AGP 9.5 + Gradle 9.6.0 + Oboe Prefab `1.11.2` + `minSdk = 28` + Detekt 2.0 → set `stages.android.enabled = true` → run `python3 harness/runner.py doctor && python3 harness/runner.py run android`.
- **CI Activation:** Pin full 40-char Action SHAs in `.github/workflows/ci.yml.template` and rename to `ci.yml` once Stage 1 is enabled and passing locally.
