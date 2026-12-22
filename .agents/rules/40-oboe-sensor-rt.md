---
trigger: glob
globs: "**/audio/**, **/sonar/**, **/sensor/**, **/camera/**, **/*oboe*, **/*audio*, **/*sensor*"
description: "Oboe real-time audio callback hard invariants, Full-Duplex UNPROCESSED active sonar, and CLOCK_BOOTTIME multi-sensor sync."
---
# 40-oboe-sensor-rt

## Hard Real-Time Audio Callback Invariants (`// @dista-rt-critical`)
- Mark every file or function reachable from Oboe `onAudioReady` with `// @dista-rt-critical`.
- **STRICTLY FORBIDDEN** anywhere in the reachable call graph of `onAudioReady`:
  - Heap allocation/deallocation (`new`, `delete`, `malloc`, `free`, `std::vector` growth, `std::string`, `std::function` heap capture, `std::shared_ptr` last-reference destruction).
  - Blocking locks or waits (`std::mutex`, `std::lock_guard`, `std::condition_variable`, `sleep`, syscalls).
  - File or network I/O, Android logging (`__android_log_print`), `std::cout`/`printf`, JNI calls, or blocking Oboe stream lifecycle calls (`close()`/`stop()`).
  - Unbounded loops or data-dependent iterative solvers (run FFT/OS-CFAR/OMP on the dedicated Audio DSP worker thread fed via a preallocated lock-free SPSC ring buffer, NOT inside `onAudioReady`).
- Document ring-buffer capacity, SPSC/MPSC discipline, and explicit overflow/drop counters.

## Oboe Full-Duplex Active Sonar Policy (Proposal §1.2, §2.2, ADR-001)
- Target `minSdk = 28` AAudio via Oboe Prefab AAR; request `PerformanceMode::LowLatency` and `SharingMode::Exclusive` with verified fallback to `Shared`.
- Request **`InputPreset::Unprocessed`** to bypass AEC/NS/AGC; query and record `AudioManager.PROPERTY_SUPPORT_AUDIO_SOURCE_UNPROCESSED` plus actual negotiated backend, sample rate, format, channel count, sharing mode, and frames-per-burst. Never hardcode burst size or assume requested == actual.
- Serialize stream `open`/`start`/`stop`/`close`/reconnect on a non-RT control thread; handle device disconnect/route changes cleanly via Oboe error callbacks while keeping callback objects alive until stream teardown settles.
- Detect ADC clipping (`|x| >= 0.99` full-scale) and propagate `c_clip` + PSR metrics to downstream fusion; never emit unverified claims about latency or xruns without physical-device measurements per `harness/templates/DEVICE.md`.

## Unified Cross-Sensor Clock Domain (`ADR-001`)
- Standardize ALL cross-sensor timestamps (Oboe audio frames, Camera2 frames, IMU samples) in **nanoseconds on `CLOCK_BOOTTIME`**:
  - Oboe/AAudio: call `AudioStream::getTimestamp(CLOCK_BOOTTIME, &framePosition, &timeNanoseconds)`.
  - `SensorManager` / `ASensorManager`: `SensorEvent.timestamp` is natively `CLOCK_BOOTTIME`.
  - Camera2: inspect `CameraCharacteristics.SENSOR_INFO_TIMESTAMP_SOURCE`. If `REALTIME`, `SENSOR_TIMESTAMP` is natively `CLOCK_BOOTTIME`. If `UNKNOWN`, measure `(clock_gettime(CLOCK_BOOTTIME) - clock_gettime(CLOCK_MONOTONIC))` offset, log the fallback mode explicitly, and let SWF online $\delta_t$ absorb residual latency.
- Enforce monotonic timestamp ordering per sensor stream; reject or flag stale/out-of-order samples rather than silently feeding negative $\Delta t$ into IMU preintegration.
