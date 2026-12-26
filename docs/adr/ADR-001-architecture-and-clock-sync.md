# ADR-001: Monorepo Architecture, Oboe Prefab, minSdk 28, and CLOCK_BOOTTIME Synchronization

- **Status:** Accepted
- **Date:** 2026-12-23
- **Owner:** Solo Maintainer (Dista)
- **Spec Reference:** [dista_proposal.md](../spec/dista_proposal.md) (canonical DOCX: [dista_proposal.docx](../spec/dista_proposal.docx))

## Context
Dista is a 4-stage research-to-production wall-distance estimation system fusing Active Acoustic Sonar (Up-Down LFM Chirp, Matched Filter, OS-CFAR, OMP), Optical Flow (Camera2 `YUV_420_888`, Inverse Compositional KLT, Structure Tensor), and IMU On-Manifold Preintegration ($SO(3)$) inside a Sliding-Window Factor Graph (SWF) with Levenberg-Marquardt and Schur Complement Marginalization (FEJ), plus an Adaptive ESKF baseline.

Before writing product code, we must lock architectural boundaries, Android SDK/NDK compatibility, Oboe integration, and hardware timestamp domains to eliminate coding slop, cross-language math drift, and hidden runtime bugs.

## Decisions

### 1. Single Monorepo with Strict Layer Boundaries
Repository layout:
- `research/` — Stage 1 (3D Room Image-Source Simulation, SWF/ESKF reference, Monte-Carlo CRLB/ZZB/NEES) and Stage 3 (offline real-log calibration) in Python 3.12+. Exports deterministic `golden_vectors/`.
- `native-core/` — Pure C++17 numerical & DSP core (Chirp/PFFFT/OS-CFAR/OMP, IC-KLT/Structure Tensor, $SO(3)$ IMU Preintegration, Eigen SWF + Schur FEJ). **Hard boundary:** ZERO `#include <android/...>`, `<jni.h>`, or `<oboe/...>`. Must build and pass GoogleTest + ASan/UBSan + Python golden-vector equivalence on Linux x86_64 host.
- `android/` — Stage 2 (Multi-Sensor Logger APK) and Stage 4 (Real-Time Fusion APK). Contains:
  - `app/src/main/cpp/`: Narrow JNI facade, Oboe full-duplex RT audio stream, hardware timestamp bridge, linking `native-core` statically.
  - `app/src/main/java/.../platform/`: Camera2 (`YUV_420_888`), `SensorManager`, Logger I/O, lifecycle owners.
  - `app/src/main/java/.../ui/`: Pure Jetpack Compose UI consuming immutable state and emitting events (no native handles, no hardware APIs).
- `harness/` & `.agents/` — Deterministic verification runner, Antigravity rules, lifecycle hooks, and skills.

### 2. Oboe Integration via Prefab AAR (Not Source Submodule)
- Use Google Maven Prefab package `com.google.oboe:oboe:1.11.2` with `buildFeatures { prefab = true }` and `-DANDROID_STL=c++_shared`.
- Rationale: Official Oboe recommendation for production apps; ships 16 KB page-size compliant binaries and public `FullDuplexStream.h`; avoids compiling third-party C++ sources or polluting first-party static analysis.

### 3. Android `minSdk = 28` and Primary ABI `arm64-v8a`
- **`minSdk = 28` (Android 9 Pie):** Verified in Oboe's `AAudioLoader.cpp`, `AAudioStreamBuilder_setInputPreset` and `AAudioStream_getInputPreset` require API 28 (`__ANDROID_API_P__`). Dista mandates `InputPreset::Unprocessed` to bypass AEC/NS/AGC for ultrasonic LFM chirps. Setting `minSdk = 28` eliminates legacy OpenSL ES fallback branches and also guarantees Camera2 `LENS_DISTORTION`.
- **Permissions:** Declare `android.permission.HIGH_SAMPLING_RATE_SENSORS` in `AndroidManifest.xml` (required on API 31+ for IMU $\ge 200\,\text{Hz}$).
- **ABI:** Target `arm64-v8a` as the production ABI (guaranteed ARMv8 NEON SIMD without 32-bit runtime dispatch; add `x86_64` only in debug emulator variants if needed).

### 4. Unified Hardware Clock Domain: `CLOCK_BOOTTIME` (Refinement to Proposal §2.2)
- Proposal §2.2 mentions tagging Audio and IMU on `CLOCK_MONOTONIC`.
- Verified Android HAL/SDK reality:
  - `SensorManager` (`SensorEvent.timestamp`) always uses **`CLOCK_BOOTTIME`** (`SystemClock.elapsedRealtimeNanos()`).
  - `Camera2` (`CaptureResult.SENSOR_TIMESTAMP`) uses **`CLOCK_BOOTTIME`** on devices reporting `SENSOR_INFO_TIMESTAMP_SOURCE == REALTIME`, and uncalibrated monotonic time when `UNKNOWN`.
  - `Oboe` / `AAudio` directly supports `AudioStream::getTimestamp(CLOCK_BOOTTIME, ...)` (verified in `AudioStreamAAudio::getTimestamp`).
- **Decision:** Standardize the internal cross-sensor timebase on **`CLOCK_BOOTTIME`** (nanoseconds).
  - Query `CameraCharacteristics.SENSOR_INFO_TIMESTAMP_SOURCE` at startup and record it in every session log header.
  - When a device reports `UNKNOWN`, measure the instantaneous `(CLOCK_BOOTTIME - CLOCK_MONOTONIC)` offset at session start (and periodically) to map frames into `CLOCK_BOOTTIME`, letting the SWF online time-offset state $\delta_t$ absorb residual latency.

### 5. Solo Governance & Risk Tiers
- Single maintainer working with Antigravity agents.
- Protect `main` via GitHub Required CI Status Checks and local Antigravity `PreToolUse` hooks (no multi-person approval rules that would block solo merges).
- Use 3 Risk Tiers (Tier 0 / Tier 1 / Tier 2) with **Automated Verification BEFORE Independent Read-Only Subagent Audit**.

## Consequences
- Every C++ algorithm can be audited against Python ground truth on Linux in seconds before touching an Android device.
- Timestamp synchronization remains drift-free across device suspend/resume cycles.
- Dropping API < 28 sacrifices <5% legacy devices in exchange for dramatically cleaner, deterministic audio/camera code.

## Related decision

[ADR-003: six-second end-to-end online measurement](ADR-003-six-second-online-measurement.md) defines the owner-approved duration and result deadline for default Measure mode without changing this ADR's architecture and clock-domain invariants.
