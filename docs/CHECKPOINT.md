# Dista — Work-in-Progress Checkpoint & Workstation Handoff

- **Checkpoint Date:** 2026-12-23
- **Active Branch:** `feat/module-d-sonar-logger`
- **Base Branch:** `main` (`399af6e`)
- **Last Fully Verified Code SHA:** `242c5ebf2c0343258bf227fb53d48ccb47d7a7df` (ALL CI gates `PASS` — see §3)
- **Remote Repository:** `https://github.com/khanhpn308/dista`

---

## 1. Quick Start on the New Linux Workstation

```bash
# 1. Clone and check out the active feature branch
git clone https://github.com/khanhpn308/dista.git
cd dista
git checkout feat/module-d-sonar-logger

# 2. One-shot Linux dependency install (APT + uv + .venv + clang-format/tidy 23.1.8 + JDK 21 + Android SDK/NDK/CMake + Gradle warm)
bash scripts/setup_linux.sh

# 3. Activate environment in your shell
source ~/.bashrc
source .venv/bin/activate

# 4. Verify all toolchains and run full CI gate suite
python3 harness/runner.py doctor
python3 harness/runner.py run ci
```

### Ready-to-Use Prompt for Antigravity on the New Machine
> Đọc `AGENTS.md` và `docs/CHECKPOINT.md`. Nếu máy chưa cài dependency thì chạy `bash scripts/setup_linux.sh`, sau đó kiểm tra `python3 harness/runner.py doctor` rồi tiếp tục các bước còn dở của Module D (mục 4 & 5 trong `docs/CHECKPOINT.md`).

---

## 2. Current Implementation Status

| Track / Stage | Status | Details |
|---|---|---|
| **Harness & Governance (`main` `399af6e`)** | **DONE** | `AGENTS.md`, `ADR-001`, `.agents/rules/`, `.agents/hooks.json`, `.agents/skills/`, `harness/runner.py` v0.2, `harness/profile.json` (`python`, `native_host`, `android` all enabled). |
| **Module D — Python (`research/`)** | **DONE (Verified)** | Hann-windowed Up–Down LFM chirp (`chirp.py`), 15–22 kHz sweep profiler (`profiling.py`), multi-period median + circular phase-wrap + Doppler sonar verifier (`sonar_verify.py`), golden vector exporter (`export_golden.py`, `research/golden_vectors/module_d_chirp_48k.json`), 21 pytest tests. |
| **Module D — Pure C++17 (`native-core/`)** | **DONE (Verified)** | Zero-Android-dep `chirp_generator`, `clipping_detector`, `wav_writer`, `spsc_ring_buffer`, asymmetric `clock_normalize` (Android 11 `CLOCK_BOOTTIME`). 8 ASan/UBSan GTest tests + 1 golden-vector equivalence test, `clang-format` & `clang-tidy` 23.1.8 clean. |
| **Module D — Logger APK (`android/`)** | **DONE (Verified)** | Oboe `1.11.2` Prefab (`AAudio`, `InputPreset::Unprocessed`, 48 kHz full-duplex), Camera2 `YUV_420_888`, `SensorManager` IMU, `CLOCK_BOOTTIME` unified timebase, `JsonObjectValidator`, Jetpack Compose UI, 6 JVM tests, 16 KB ELF + `zipalign -P 16` verified, R1–R4 audit findings remediated. |
| **Module D — Real-Device Validation** | **IN PROGRESS** | First profiling sweeps & sonar captures collected on **realme RMX3461** (details in §4). OboeTester table + calibrated multi-distance ground-truth runs remain before PR. |
| **Stage 1 — Python 3D Room Sim + SWF/ESKF** | **NEXT (Not Started)** | After Module D PR merges into `main`. |
| **Stage 3 — Offline Real-Log Calibration** | **PLANNED** | Proposal §2.3 & §2.5. |
| **Stage 4 — Real-Time Fusion APK** | **PLANNED** | Proposal §2.4 (PFFFT NEON, IC-KLT, $SO(3)$ IMU, Eigen SWF + Schur FEJ). |

---

## 3. Last Verified Gate Evidence (SHA `242c5eb`)

Recorded in local `harness/out/20261223T073642Z-83f6f187/result.json` (`status: PASS`, clean git tree):
- **python:** `format_lint` PASS, `typecheck` (mypy strict) PASS, `unit_test` PASS (**21/21** passed, 0 skipped).
- **native_host:** `format` (`clang-format 23.1.8`) PASS, `host_test_asan` PASS (**8/8** GTest passed under ASan+UBSan), `static_analysis` (`clang-tidy 23.1.8`) PASS, `math_equivalence` PASS (**1/1** golden vector test passed).
- **android:** `build` (`:app:assembleDebug`) PASS, `android_lint` PASS, `kotlin_static` (`detekt` + `ktlintCheck`) PASS, `jvm_test` PASS (**6/6** passed, 0 skipped), `elf_16kb` PASS, `security` PASS.

---

## 4. In-Progress Real-Device Findings (`realme RMX3461`)

Test device verified via Dista Logger APK:
- **Device:** `realme RMX3461` | Android 11 (`SDK 30`) | `arm64-v8a`
- **Audio capabilities:** `supports_audio_source_unprocessed = true`, negotiated `AAudio`, `48000 Hz`, mono in/out, `exclusive_input = true`, `exclusive_output = false`, `input_burst_frames = 96`, `output_burst_frames = 192`, `dropped_samples = 0`, `clipped = false`.
- **Camera2:** `camera_id = "0"`, `640x480`, `SENSOR_INFO_TIMESTAMP_SOURCE = REALTIME` (`CLOCK_BOOTTIME`), `lens_intrinsic_calibration = [2943.75, 2943.75, 2000.0, 1500.0, 0.0]`.

### 4.1. Completed 15–22 kHz Speaker × Mic Profiling Sweeps (recorded on commit `242c5eb`)

| Session ID (local `data/recordings/`) | `in_id` | `out_id` | Peak Freq & Level | Profiler Recommended Band |
|---|---:|---:|---|---|
| `session_20261223_144614_profiling_sweep` | 19 | 3 | `18875 Hz` (`-27.83 dB`) | `[15000, 16750] Hz` (`B = 1750 Hz`) |
| `session_20261223_144631_profiling_sweep` | 21 | 3 | `18875 Hz` (`-27.54 dB`) | `[19500, 20500] Hz` (`B = 1000 Hz`) |
| `session_20261223_144657_profiling_sweep` | 19 | 2 | `21125 Hz` (`-29.05 dB`) | `[16750, 18750] Hz` (`B = 2000 Hz`) |
| `session_20261223_144715_profiling_sweep` | 21 | 2 | `21125 Hz` (`-31.72 dB`) | `[15000, 22000] Hz` (`B = 7000 Hz`) ← widest flat response |

### 4.2. Earlier Preliminary `sonar_up_down` Captures (pre-`8590482` APK)
4 captures (`133745`, `140230`, `141120`, `141146`) all passed `sonar_verify` (`accepted: true`, unclipped, `PSR` 22–57, estimated distances `0.227–0.265 m`), confirming echo detection works end-to-end. Because they preceded commits `8590482`/`242c5eb` (Hann chirp window + `audio_negotiated` metadata), fresh calibrated captures at `0.5 m, 1.0 m, 2.0 m, 3.0 m` should be collected on the latest APK.

---

## 5. Exact Next Steps to Resume

1. **Finalize Hardware Band & Route Selection (`realme RMX3461`):**
   - Compare full frequency-response plots of `in=21, out=2` (`144715`) vs `in=19, out=2` (`144657`) to lock `[f0, f0 + B]` (target `B >= 4 kHz`, e.g. `16–20 kHz` or `15–20 kHz`) and confirm SNR above ambient noise.
2. **Complete OboeTester Protocol Table (`docs/hardware/oboetester_protocol.md` §3):**
   - Connect phone via USB (`adb devices -l`), run OboeTester Round-Trip Latency (5x) + 60s Full-Duplex Glitch test on the selected route, and replace the `BLOCKED` placeholder table in `docs/hardware/oboetester_protocol.md`.
3. **Collect Ground-Truth Multi-Distance Sonar Captures (`0.5 m, 1.0 m, 2.0 m, 3.0 m`):**
   - Install latest debug APK (`./android/gradlew -p android :app:installDebug`), record `sonar_up_down` at 4 measured wall distances (plus one slow hand-motion Doppler pass), pull via `adb pull`, and verify with:
     ```bash
     PYTHONPATH=research/src python3 -m dista_research.sonar_verify \
       data/recordings/<session>/audio_rx.wav --f0-hz <f0> --bandwidth-hz <B>
     ```
4. **Close Out Module D PR:**
   - Commit the completed hardware report (`docs/hardware/oboetester_protocol.md` + any tuned defaults if needed).
   - Run `python3 harness/runner.py run ci` (all `PASS` on clean SHA).
   - Run `independent-audit` (fresh read-only subagent on exact SHA).
   - Open PR `feat/module-d-sonar-logger` → `main` via `ship-pr` skill (and activate `.github/workflows/ci.yml` with pinned 40-char Action SHAs if desired).
5. **Start Stage 1 (Python 3D Room Simulation & SWF/ESKF):**
   - Create a new branch from `main` after Module D merges, classify as Tier 2, draft `PLAN.md` per `plan-task` + `dista-math-sim` skills.

---

## 6. Local-Only Files NOT Stored in Git (Transfer Separately If Needed)

Per `.agents/rules/00-core-governance.md` and `.gitignore`, raw recordings and build outputs are excluded from Git:
- **`data/recordings/` (~25.7 MB, 8 sessions listed in §4 + `sessions_manifest.json`):** Already uploaded to a private **GitHub Draft Release** (`handoff-recordings-20261223`, asset `dista-recordings-20261223.tar.gz`, SHA-256 `17b181e2eaeaec81d8ec4dab2ccefa0f0f597ed630389bf57744b7be6ec73d9e`) so raw WAV files stay out of Git history and private to `khanhpn308`. Restore on the new machine inside repo root after `gh auth login`:
  ```bash
  gh release download handoff-recordings-20261223 --repo khanhpn308/dista
  sha256sum dista-recordings-20261223.tar.gz
  tar -xzf dista-recordings-20261223.tar.gz
  rm dista-recordings-20261223.tar.gz
  ```
- **`harness/out/`:** Re-generated locally on the new machine via `python3 harness/runner.py run ci`.
- **GitHub `main` branch note:** Local `main` is at `399af6e` (ancestor of `feat/module-d-sonar-logger`). Because Dista's governance hook (`harness/hooks/pre_command_guard.py`) blocks agents from pushing directly to remote `main`, if `main` has not been pushed yet, run once manually as repo owner:
  ```bash
  git push -u origin main
  ```
