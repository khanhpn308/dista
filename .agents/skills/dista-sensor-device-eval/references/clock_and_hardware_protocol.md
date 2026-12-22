# Dista Hardware Clock, Sensor Configuration & Logger Schema Reference

## 1. Cross-Sensor Timebase (`CLOCK_BOOTTIME` in Nanoseconds — ADR-001)
- **Oboe / AAudio:** `stream->getTimestamp(CLOCK_BOOTTIME, &framePos, &timeNanos)`. Interpolate per-sample timestamps linearly between consecutive hardware timestamp anchors; reject non-monotonic anchors.
- **IMU (`SensorManager` / `ASensorManager`):** `SensorEvent.timestamp` is natively `CLOCK_BOOTTIME`. Request `SENSOR_DELAY_FASTEST` (or explicit `<= 5000 us` period for $\ge 200\,\text{Hz}$) with `android.permission.HIGH_SAMPLING_RATE_SENSORS`.
- **Camera2:**
  - Read `CameraCharacteristics.SENSOR_INFO_TIMESTAMP_SOURCE`.
  - `REALTIME (1)`: `CaptureResult.SENSOR_TIMESTAMP` / `Image.getTimestamp()` is natively `CLOCK_BOOTTIME`.
  - `UNKNOWN (0)`: Sample `(clock_gettime(CLOCK_BOOTTIME) - clock_gettime(CLOCK_MONOTONIC))` at session start (median of 5 paired reads) and record `clock_offset_boottime_minus_monotonic_ns` in `session_meta.json` so offline/online stages map frames consistently and SWF $\delta_t$ absorbs residual offset.

## 2. Audio Callback Nominal Budget
$$T_{\mathrm{budget}} = \frac{N_{\mathrm{frames}}}{f_s}$$
- At $f_s = 48\,\text{kHz}$: 96 frames = 2.00 ms, 192 frames = 4.00 ms, 256 frames = 5.33 ms.
- Keep `onAudioReady` execution strictly $< 25\%$ of $T_{\mathrm{budget}}$ (pure ring-buffer copy + precomputed chirp playback); perform Band-pass, PFFFT, OS-CFAR, and OMP on the Audio DSP worker thread.

## 3. Stage 2 Logger Session Layout (Versioned Schema `v1`, Never Commit to Git)
```text
session_<YYYYMMDD_HHMMSS>_<device_slug>/
├── session_meta.json     # schema_version, git_sha, device model/API/ABI, negotiated Oboe config,
│                         # Camera2 intrinsics/distortion/timestamp_source, clock offset, temp_c
├── audio_rx.pcm          # interleaved float32 or int16 LE + audio_anchors.csv (frame_idx, t_boottime_ns, xruns, clipped)
├── audio_tx_meta.csv     # chirp_id, start_frame_idx, t_boottime_ns, direction (up/down)
├── imu.csv               # t_boottime_ns, sensor_type (acc/gyro/temp), x, y, z
├── camera_luma.bin       # raw Y-plane (640x480 uint8) + camera_frames.csv (frame_id, t_boottime_ns, exposure_ns, iso)
└── ground_truth.csv      # t_boottime_ns, laser_distance_m, incidence_angle_deg, surface_label, ambient_db
```
