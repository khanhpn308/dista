# Physical Device Multi-Sensor Evaluation (Dista)

- **Candidate SHA vs Baseline SHA:**
- **Device Model / SoC / Android OS & API / ABI:**
- **Sensor Hardware Configuration (Negotiated Actuals):**
  - Oboe Backend / Sharing / Performance Mode / InputPreset / `PROPERTY_SUPPORT_AUDIO_SOURCE_UNPROCESSED`:
  - Actual Sample Rate ($f_s$) / Format / Channels / Frames-per-Burst ($N_{\mathrm{frames}}$) / Nominal Callback Budget $T_{\mathrm{budget}} = N_{\mathrm{frames}} / f_s$:
  - Camera2 Resolution / FPS / `SENSOR_INFO_TIMESTAMP_SOURCE` (`REALTIME` vs `UNKNOWN`) / EIS & NR Disabled / Intrinsics Source:
  - IMU Actual Rates (Accel Hz, Gyro Hz, Ambient Temp sensor present?):
  - `CLOCK_BOOTTIME` Sync Mode & Measured Offset (if `UNKNOWN` camera fallback):
- **Scenario Matrix (Proposal §2.5):**
  - Surface Material (painted wall / glass / wood / fabric), Distance Range ($0.3\text{–}3.0\,\text{m}$), Incidence Angle, Ambient Noise (dB), Laser Ground Truth Device & Tolerance:
- **Lifecycle & Stress Checks:** Permission deny/regrant, background/foreground, audio route disconnect/reconnect, plane-switch Partial Reset.

| Metric | Baseline | Candidate | Target Limit | Verdict |
|---|---|---|---|---|
| `onAudioReady` p99 / max duration vs $T_{\mathrm{budget}}$ | | | $< 25\%$ budget | |
| Audio Xruns / Underruns over test duration | | | 0 | |
| End-to-end Ranging RMSE / MAE / P95 vs Laser GT | | | | |
| Wall-Normal Angle Error (deg) & Outlier Rate | | | | |
| 3-Thread Latency (Audio DSP / KLT+IMU / SWF ms) & Update Rate (Hz) | | | $\ge 15\text{–}30\,\text{Hz}$ | |
| CPU (%) & RAM (MB) via Perfetto / `android-profiler` | | | | |

- **Unsupported Metrics / Device Limitations:**
- **Sanitized Artifact / Trace Link (no raw mic/camera dumps):**
- **Verdict:** PASS / FAIL / BLOCKED
