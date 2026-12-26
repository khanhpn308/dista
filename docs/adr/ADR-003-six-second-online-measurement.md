# ADR-003: Six-second end-to-end online measurement (Android)

- **Status:** Accepted product requirement (owner direction 2026-12-26); implementation and device acceptance pending.
- **Scope:** Default Measure mode, real A+B+C+D fusion. Supersedes only the post-STOP processing target of the first experimental APK for future measurement candidates.
- **References:** [Canonical proposal §2.4, §2.6 and §3.5](../spec/dista_proposal.md), [ADR-001: architecture and clock sync](ADR-001-architecture-and-clock-sync.md), [first integrated APK plan](../PLAN_module_cd_device_experiment.md), [device experiment report](../module_cd_device_experiment_report.md).

## Context

Run #8 attempt 2 built the integrated experimental debug APK from exact source SHA `d4dcb61bb9adfef92c50a2978102d76a0f99ec03`. The owner reported a single stationary, tripod-mounted test at a nominal wall distance of 0.500 m: the app displayed 0.507 m, estimated sigma 0.013 m, 11 accepted echoes, 81 IMU updates, 81 keyframes and 2,490 visual observations. Approximate post-capture processing time was eight minutes (480 s), after the six-second capture. These are owner-reported device observations, not a controlled accuracy study or instrumented latency/profile trace. The actual performance bottleneck is not yet measured.

The first experimental APK intentionally processes captured sensor files after STOP. The owner now requires sensor processing during acquisition, with the measurement result available when the six-second interval ends. A shorter offline replay or six seconds plus an additional five-second processing window does not meet this requirement.

## Decision — mandatory product requirement

**A single Measure session has a six-second end-to-end budget from START to result.** Capture, signal processing, vision tracking, IMU preintegration, SWF fusion and preparation of the user-facing result run concurrently/incrementally inside that interval, not in a batch after STOP.

- Define `t_start` at the user's START action on a ready Measure screen and `t_deadline = t_start + 6 s` on a monotonic timebase. Any required permission/device readiness must be explicit before enabling START; no hidden additional capture/replay interval.
- Module A (active sonar): process actual incoming audio in the existing DSP worker path and publish timestamped validated echo candidates as available.
- Module B (optical flow and IMU): run IC-KLT on actual incoming camera frames and preintegrate actual IMU samples in timestamp order during acquisition. Retain visual and inertial contributions according to the existing estimator.
- Module C (SWF): consume synchronized real A/B factors and update the fused wall distance and uncertainty incrementally as valid inputs arrive; maintain a committed, thread-safe result snapshot.
- Module D (Android): orchestrate the bounded session, real sensor streams, worker lifecycle, timing and immutable UI state. At the six-second deadline the valid fused result and its status must already be ready; display it immediately, without a user-visible post-STOP processing phase. Ordinary rendering overhead is measured separately, not an extra algorithm-computation budget.
- Use the latest completed, sufficiently fresh and valid fused estimate within the session and existing timestamp/quality criteria; do not require computation of a sample arriving exactly at the deadline after that deadline. If there is no qualifying fused result, publish an explicit no-result/failure status at the deadline. A deadline miss, backlog or failure is recorded honestly, never reported as a successful distance.
- No post-STOP WAV/luma/IMU replay in default Measure mode, no additional batch optimization or waiting for a processing queue before presenting the result. Cleanup or summary persistence must not block presentation. Diagnostic Logger/offline replay remains separate.

## Implementation constraints

- Preserve real A+B+C fusion, existing mathematical models, validity gates, tolerances, pins, sanitizers, ABI, and the unified `CLOCK_BOOTTIME` synchronization contract. No synthetic/truth/held-invalid distance, sonar-only substitution or optical-flow removal as a speed shortcut.
- Keep Oboe callback hard RT-safe: no allocations, blocking, solver, JNI or file I/O on the RT callback. Use existing preallocated queues/workers where suitable; bound backlog, preserve timestamp ordering, log overflow/drop counts, and keep processing/teardown off the UI thread.
- Profile actual device work (including capture/queueing, sonar DSP, KLT, IMU, SWF and UI); inspect optimized native build flags and stationary keyframe rate. These are investigation items, not permission to change estimator thresholds or assume a bottleneck.
- Keep measurement data on-device; do not upload or commit raw sensor logs. Explicit Logger mode remains separate. Preserve historical experimental evidence and the repository's formal verification requirements.
- Any source/build/RT/JNI implementation is a separate Tier 2 change under an approved implementation plan; this ADR specifies the owner-approved product requirement, not a claim of implementation or approval of unspecified code changes.

## Device acceptance criteria (not yet met)

1. On an exact new experimental APK, measure `t_start`, first usable sensor input, stage/queue latencies, last qualifying fused estimate time, result-ready time, STOP and first rendered result/status. Report end-to-end latency and post-STOP wait separately; record data loss, counts, device and build identity. No simulated success or hidden work after the deadline.
2. In default Measure mode the valid fused distance, uncertainty and status are ready by `t_start + 6 s` and displayed immediately at session completion; there is no post-capture processing phase. A deadline failure must be separately counted even if a result appears later.
3. Verify a stationary wall measurement (including the nominal 0.500 m baseline) and slow-motion measurement with traceable reference distance. Verify actual acoustic/visual/inertial processing from counters and timing, not only the presence of modules in the APK. Report observed error and repeatability separately from estimator sigma; do not claim physical accuracy from the single baseline trial.
4. Verify that insufficient/invalid input produces explicit no-result at deadline, and that the app remains responsive. No weakening of existing CI gates or numeric tolerances. A successful CI build alone is not physical latency acceptance.

## Consequences

The original Run #8 experimental APK remains a historical measurement-capable offline baseline and does not satisfy the online latency target. Prior CI PASS, historical independent audit FAIL, full Monte Carlo, formal Stage 4 acceptance and physical acceptance retain their separate states. No official Release or main merge is authorized by this requirement update.
