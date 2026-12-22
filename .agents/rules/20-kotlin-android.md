---
trigger: glob
globs: "android/**/*.kt, android/**/*.kts, **/AndroidManifest.xml"
description: "Kotlin, Jetpack Compose, Camera2, SensorManager, lifecycle, and Android static analysis rules."
---
# 20-kotlin-android

## Architecture & Compose UI Purity
- Follow official Kotlin coding conventions; forbid unchecked `!!` unless strictly proven non-null with a clear invariant.
- UI (`.../ui/`) renders immutable state (`StateFlow`) and emits typed events; own state in `ViewModel` / lifecycle-scoped controllers.
- Keep Compose composables free of native JNI handles, Camera2/Sensor/Oboe APIs, blocking I/O, and per-frame heavy allocations. Use `collectAsStateWithLifecycle` and test user-visible behavior via Compose semantics.
- Keep blocking or high-frequency work off the main thread using structured concurrency and dedicated executors/handlers; cancel all work deterministically on lifecycle teardown.

## Camera2 & IMU Platform Safety (Proposal §2.2, ADR-001)
- Use **Camera2 API** directly (`YUV_420_888`, target $640\times 480$, $15\text{–}30\,\text{Hz}$):
  - Always close every acquired `Image` in a `try { ... } finally { image.close() }` block to prevent stalling the `ImageReader` queue.
  - Explicitly disable EIS (`CONTROL_VIDEO_STABILIZATION_MODE_OFF`, `LENS_OPTICAL_STABILIZATION_MODE_OFF` where supported) and software noise reduction (`NOISE_REDUCTION_MODE_OFF` / `MINIMAL`) for deterministic KLT tracking.
  - Read `LENS_INTRINSIC_CALIBRATION` and `LENS_DISTORTION` (API 28+), with documented fallback from focal length + active array + `SCALER_CROP_REGION`.
  - Query and log `CameraCharacteristics.SENSOR_INFO_TIMESTAMP_SOURCE` (`REALTIME` vs `UNKNOWN`).
- Use **SensorManager** (`TYPE_ACCELEROMETER`, `TYPE_GYROSCOPE`, optional `TYPE_AMBIENT_TEMPERATURE`):
  - Declare `android.permission.HIGH_SAMPLING_RATE_SENSORS` in `AndroidManifest.xml` for IMU rates $> 200\,\text{Hz}$ on API 31+.
  - Deliver IMU events on a dedicated background `HandlerThread`, never the UI main thread.
- Keep the JNI boundary behind a single narrow Kotlin facade (`platform/native/`). Handle permission denial/revocation, activity recreation, and background/foreground transitions cleanly.

## Static Analysis
- Every Kotlin change must pass Android Lint, **Detekt 2.0** (`dev.detekt`), and **Ktlint** formatting with zero new actionable findings.
