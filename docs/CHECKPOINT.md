# Dista — Work-in-Progress Checkpoint & Workstation Handoff

- **Checkpoint Date:** 2026-12-24
- **Active Branch:** `feat/module-a-sonar-dsp`
- **Base Branch:** `feat/module-d-sonar-logger` (`33ef19e`, open PR #1 → `main`)
- **Open Pull Requests:**
  - **PR #1 (Module D):** https://github.com/khanhpn308/dista/pull/1 (`feat/module-d-sonar-logger` → `main`)
  - **PR #2 (Module A, stacked on PR #1):** https://github.com/khanhpn308/dista/pull/2 (`feat/module-a-sonar-dsp` → `feat/module-d-sonar-logger`)
- **Last Audited Code SHA (Module A):** `907adbf5a88bae640e506e24f915ba0eaa2fe8ae` — **Independent Audit Cycle 3 `PASS`** (`0` P0, `0` P1, `0` P2; **13/13** individual CI gates `PASS`, see §3)
- **Last Docs SHA (Module A Report):** `d502afd4490ffa43d16856a249fa785cce34b922`
- **Remote Repository:** `https://github.com/khanhpn308/dista`

---

## 1. Quick Start on Tomorrow's Session / Clean Linux Workstation

```bash
# 1. Clone (or pull) and check out the active Module A branch
git clone https://github.com/khanhpn308/dista.git
cd dista
git checkout feat/module-a-sonar-dsp
git pull --ff-only

# 2. One-shot Linux dependency install (if on a fresh machine / ephemeral runtime)
bash scripts/setup_linux.sh
source ~/.bashrc
source .venv/bin/activate

# 3. Verify all toolchains and run clean-tree CI
python3 harness/runner.py doctor
python3 harness/runner.py run ci
```

### Ready-to-Use Handoff Prompt for Next Session
> Đọc `AGENTS.md`, `docs/CHECKPOINT.md`, và `docs/module_a_implementation_report.md`. Nếu môi trường chưa có toolchain thì cài bằng `bash scripts/setup_linux.sh`, chạy `python3 harness/runner.py doctor`, sau đó xử lý các task còn lại của Module A ở Mục 5 trong `docs/CHECKPOINT.md` (chạy clean-tree CI cho PR #2, kiểm chứng Doppler tay thật nếu có file thu mới, và chuẩn bị merge PR #1 → PR #2).

---

## 2. Current Implementation Status

| Track / Stage | Status | Details |
|---|---|---|
| **Harness & Governance (`main` `399af6e`)** | **DONE** | `AGENTS.md`, `ADR-001`, `.agents/rules/`, `.agents/hooks.json`, `.agents/skills/`, `harness/runner.py` v0.2, `harness/profile.json` (`python`, `native_host`, `android`). |
| **Module D — Logger & Calibration (PR #1 `33ef19e`)** | **CODE DONE / HW TABLE OPEN** | Updated chirp defaults (`40 ms / 40 ms / 160 ms`, `16–20 kHz` Hann), 10 real-device captures analyzed (`out_id=3, in_id=19` winner), `docs/module_d_report.md` & `docs/module_a_implementation_spec.md` committed. Remaining on PR #1: OboeTester table in `docs/hardware/oboetester_protocol.md`, optional `3.0 m` + Doppler capture, clean-tree CI & audit. |
| **Module A — Stage 1 Python (`research/`)** | **DONE (Verified & Audited)** | `sonar_dsp.py`, `bounds.py`, `config.py`, `export_module_a_golden.py` (`module_a_dsp_48k.json` `188.7 KB`). Raw clipping gate, unified FFT BP+MF+Hilbert (`N_fft=16384`), motion-adaptive median stacking (`M=5`/`M=1` + 3-frame decay), DP calibration & `1.5 ms` exclusion, OS-CFAR (`rank=0.75`, `alpha=1.30`) + NMS + MAD-PSR, Complex OMP (baseband demod + RELAX), Doppler pairing (`v_r > 0` closing), CRLB/ZZB Monte-Carlo. `36/36` pytest, `mypy --strict`, `ruff`. |
| **Module A — Stage 2 Pure C++17 (`native-core/`)** | **DONE (Verified & Audited)** | Pinned `marton78/pffft` (`c136dfb36314058c8e2fcbca5cd5a113b083ea26`, `<pffft/pffft.h>` strictly in `sonar_dsp.cpp`), zero-alloc `OmpWorkspace`, silence/noise-gated `SonarStreamProcessor` (`AcquirePhaseAndDrain` energy/median-floor/inter-period/spacing gates + `period_samples_ > 200` guard + `solve_support` rollback). `18/18` GTest ASan+UBSan, `2/2` Golden Vectors, `clang-format` & `clang-tidy 23.1.8` clean, zero Android/JNI/Oboe includes. |
| **Module A — Android NDK Off-RT Worker (`android/`)** | **DONE (Verified & Audited)** | `SonarDspWorker` (`arm64-v8a` NEON, 16 KB ELF + `zipalign -P 16`), opt-in `LoggerConfig::enable_realtime_dsp = false`. `OboeSonarLogger::onAudioReady` untouched. `out_rate` & `drained_startup_frames` passed by value to `RunIoLoop`; hardware timestamps paired strictly as `(ts.position - drained_startup_frames, norm.boottime_ns)` with negative-offset extrapolation and partial-write timestamp trim in `PushPcm()`. |
| **Module A — Independent Audit** | **PASS (Cycle 3)** | Cycle 1 (`e0f3de4`) `FAIL` → fixed `ad05955`; Cycle 2 (`ad05955`) `FAIL` → fixed `907adbf`; **Cycle 3 (`907adbf`) `PASS`** (`0` P0, `0` P1, `0` P2). |
| **Next Stages (Module B / C / Stage 4)** | **PLANNED** | Stage 1 Python 3D Room Sim + Visual/IMU/SWF-ESKF; enable `enable_realtime_dsp = true` once Stage 4 consumer is wired. |

---

## 3. Last Verified Gate Evidence (Code SHA `907adbf`)

All **13/13** individual gates passed (`0` failures, `0` errors, `0` skipped) on the exact 6-file diff committed as `907adbf`:
- **`python` (`harness/out/20261224T164302Z-e96fa96a/result.json`):** `format_lint` PASS, `typecheck` (mypy strict) PASS, `unit_test` PASS (**36/36** pytest).
- **`native_host` (`harness/out/20261224T164307Z-a1935f8f/result.json`):** `format` PASS (`FORMAT OK: 17 C/C++ file(s) clean`), `host_test_asan` PASS (**18/18** GTest ASan+UBSan), `static_analysis` PASS (`clang-tidy 23.1.8`), `math_equivalence` PASS (**2/2** Golden Vectors).
- **`android` (`harness/out/20261224T164829Z-bf9031ed/result.json`):** `build` (`:app:assembleDebug`, `arm64-v8a`) PASS, `android_lint` PASS, `kotlin_static` (`detekt` + `ktlintCheck`) PASS, `jvm_test` PASS (**6/6**), `elf_16kb` PASS (`zipalign -P 16` + 4/4 `.so`), `security` PASS.
- **`harness/tests`:** **27/27** OK (`3.385s`).

> **Clean-tree caveat:** Each `result.json` reported overall `status: BLOCKED` solely because the pre-commit working tree held the 6 modified files (subsequently committed as `907adbf`) plus 3 intentionally untracked local user files (`echo_profiles_comparison.png`, `outid=2-inid=21.zip`, `outid=3-inid=19.zip`). Run `python3 harness/runner.py run ci` on a clean checkout tomorrow to record an overall `PASS` `result.json`.

---

## 4. Verified Real-Device Results (`realme RMX3461`, Android 11 SDK 30)

Locked configuration: `48 kHz`, `16–20 kHz` Hann, `40 ms / 40 ms / 160 ms`, `N_fft = 16384`, `cfar_rank_ratio = 0.75`, `cfar_alpha = 1.30`, `direct_path_exclusion_s = 1.5 ms`.
- **Selected route `out_id = 3, in_id = 19` (14–21 dB stronger than `out_id = 2, in_id = 21`):**
  - **5/5** mid-frame hits across `0.5, 1.0, 1.5, 2.0, 2.5 m` (errors `+0.73` to `+3.89 cm`), **`0/260` frames** false positive `< 0.28 m`.
  - Hit rates (`±6 cm`): `0.5 m` `63.4%`, `1.0 m` `98.6%`, `1.5 m` `78.4%`, `2.0 m` `97.9%`, `2.5 m` `82.6%`.
- **Control route `out_id = 2, in_id = 21`:** `0.0–2.0%` hit, `0/5` mid hits, `0/265` frames `< 0.28 m` FP.
- **Synthetic validation:** Continuous-time Doppler `[-0.5..+0.5] m/s` (`<= 0.01 mm` range err, `<= 1.75 mm/s` velocity err); Complex OMP `6.0 cm < FWHM_0 (11.22 cm)` resolves 2 paths across `0°/90°/135°`; Monte-Carlo CRLB/ZZB matches §1.9.

---

## 5. Remaining Tasks for Tomorrow (Module A)

Module A's **code implementation, 13/13 CI gates, and Independent Audit Cycle 3 (`PASS`) are complete**. Only the following physical-hardware, release-hygiene, and optional follow-up items remain:

### Priority 1 — Physical-Hardware & Merge Hygiene (Before Closing Module A)
1. **Real Moving-Hand Doppler Capture (`out_id=3, in_id=19`):**
   - Collect 1–2 short `sonar_up_down` sessions moving a hand/board slowly at `0.1–0.5 m/s` on `realme RMX3461` (`out_id=3, in_id=19`), run offline `SonarDspPipeline`, and verify real-world `v_r` sign (`> 0` closing) and range stability (`M = 1` auto-switch).
2. **Clean-Tree CI Run (`result.json` overall `PASS`):**
   - On a clean checkout of `feat/module-a-sonar-dsp` (without the 3 untracked local files), run `python3 harness/runner.py run ci` to confirm overall `PASS` across `python`, `native_host`, and `android`.
3. **PR Merge Sequence (Manual Owner Action):**
   - Finish Module D PR #1 (`docs/hardware/oboetester_protocol.md` OboeTester table) and merge PR #1 into `main`.
   - Rebase/retarget PR #2 (`feat/module-a-sonar-dsp`) onto `main` and merge PR #2.

### Priority 2 — Optional Non-Blocking P3 Polish (Can Defer to Stage 4)
4. **Config-ify `AcquirePhaseAndDrain()` thresholds:** Move hardcoded `1e-4`, `1e-9`, `5.0`, `40U` into `SonarDspConfig` fields (`native-core/src/sonar_dsp.cpp`).
5. **Additional unit tests:** Add continuous white-noise rejection test for `SonarStreamProcessor` and negative-offset anchor extrapolation coverage.
6. **Minor cleanup:** Fix legacy prose `v_r = -n^T v_k` in `docs/spec/dista_proposal.md:41` (`+n^T v_k` in code); guard `SonarDspPipeline::MatchedFilter()` on moved-from objects; expose live `dsp_dropped_in`/`dsp_dropped_out` in `OboeSonarLogger::GetInfo()` while running.

### Priority 3 — Next Module Kickoff (After Module A Merges)
7. Start **Module B / Module C** (Stage 1 Python 3D Room Sim + Visual/IMU/SWF-ESKF) or wire Stage 4 consumer to enable `LoggerConfig::enable_realtime_dsp = true` and read `SonarDspWorker::PopOutputs()`.

---

## 6. Ephemeral Runtime & Local-Only Files Note

- **Colab Runtime Warning:** `/content/dista` and `/root/Android/Sdk` live on an ephemeral runtime and will reset when the session disconnects. **All Module A code, reports, and this checkpoint are safely pushed to `origin/feat/module-a-sonar-dsp` (PR #2).**
- **Untracked local files intentionally excluded from Git:** `echo_profiles_comparison.png`, `outid=2-inid=21.zip`, `outid=3-inid=19.zip`, `app-debug (1).apk`, `harness/out/`. Keep raw recordings outside Git per `.agents/rules/00-core-governance.md`.
