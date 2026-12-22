---
name: dista-sensor-device-eval
description: >-
  Configure, integrate, and evaluate Dista's Oboe full-duplex active sonar, Camera2 YUV_420_888,
  high-rate IMU, CLOCK_BOOTTIME synchronization, Logger APK schema, and real-device ground-truth tests.
---
# dista-sensor-device-eval

Use for Stage 2 (Logger APK) and Stage 4 (Real-Time APK) hardware integration and physical-device evaluation. Read rules `20-kotlin-android` and `40-oboe-sensor-rt`, plus [clock_and_hardware_protocol.md](./references/clock_and_hardware_protocol.md).

## Procedure
1. **Verify Hardware & Clock Contract (ADR-001):**
   - Configure Oboe Full-Duplex AAudio (`minSdk = 28`, `InputPreset::Unprocessed`, `PerformanceMode::LowLatency`, `SharingMode::Exclusive` with `Shared` fallback).
   - Record negotiated audio properties (backend, actual sample rate, channels, frames-per-burst, `PROPERTY_SUPPORT_AUDIO_SOURCE_UNPROCESSED`).
   - Query Camera2 `SENSOR_INFO_TIMESTAMP_SOURCE` (`REALTIME` vs `UNKNOWN`), `LENS_INTRINSIC_CALIBRATION`, `LENS_DISTORTION`, disable EIS/OIS/NR, and guarantee `Image.close()` in `try/finally`.
   - Use **`CLOCK_BOOTTIME`** (ns) across Oboe `getTimestamp(CLOCK_BOOTTIME, ...)`, Camera2, and `SensorManager` (with `HIGH_SAMPLING_RATE_SENSORS`).
2. **Enforce RT Audio & Multi-Thread Isolation:**
   - Mark `onAudioReady` call graph with `// @dista-rt-critical`; pass samples to DSP worker via bounded lock-free SPSC ring buffer with overflow counters.
   - Write Stage 2 Logger files strictly on a dedicated background I/O thread using the versioned session schema in [clock_and_hardware_protocol.md](./references/clock_and_hardware_protocol.md).
3. **Physical Device Protocol & Ground Truth:**
   - Never extrapolate real-device latency, xruns, acoustic frequency response, or ranging accuracy from an emulator or code inspection.
   - Follow the test matrix (surface materials, distances $0.3\text{–}3.0\,\text{m}$, incidence angles, ambient noise, $\ge 3$ Android models, laser ground truth) from Proposal §2.5–§2.6.
   - Record every measurement for the exact candidate SHA in [DEVICE.md](../../../harness/templates/DEVICE.md), including callback duration vs budget $T_{\mathrm{budget}} = N_{\mathrm{frames}} / f_s$, xruns, 3-thread CPU/RAM load, and ranging RMSE/P95.
   - If no physical Android device is connected or a required metric cannot be measured, report `BLOCKED`.
