# Targeted C+D stationary-ranging diagnostics

- Date: 2026-12-26; branch: `feat/module-c-swf-backend`; Tier 2 (JNI boundary and observational SWF instrumentation).
- Parent checkpoint: `3213e0cbe201dc77d701f1ef05426b313546d7f5`; historical experimental APK source: `d4dcb61bb9adfef92c50a2978102d76a0f99ec03`.
- Owner approved a small diagnostic capture after reporting that Measure removes raw recordings. Explicit storage requirement: a separate user-accessible folder, not Android/data. The owner previously rejected a repeated broad legacy capture or new audit loop before experimental builds.

## Scope

Keep the same measured sensor input, sonar candidate extraction, visual-inertial processing, bootstrap, SWF association and estimator math. No pin, sanitizer, gate, threshold, tolerance, calibration or algorithm modification. Do not solve the six-second online architecture in this diagnostic candidate.

Record an optional derived CSV during offline measurement. Use one row schema for sonar frame/direct-path and every produced paired echo candidate (TOF, PSR, candidate distance, up/down lags), bootstrap winner and plane offset, per-keyframe selected acoustic candidate when accepted, acceptance/validity flags, fused distance/sigma, and steady-clock timing of metadata I/O, sonar DSP, VIO/IMU, SWF initialization and each SWF update, plus final native result/status and elapsed time. Join echo candidates to bootstrap/keyframes by packet timestamp and candidate index. An unaccepted keyframe records no selected index; no implication that every rejected candidate has a recorded rejection reason. Missing floating values are nan, unavailable indices/flags are -1, absent timestamps are 0. Bootstrap distance is the initialized plane offset, not necessarily phone-to-plane distance. Timing is native measurement time, not full START-to-visible-result latency. Status is the existing native status enum. No raw PCM, camera pixels or IMU samples are exported.

Store the one small CSV per processed Measure session at shared **Download/Dista-Diagnostics/**, unique session/time filename. On Android 10+ publish with MediaStore Downloads and finalize before exposing; Android 9 uses public Downloads with WRITE_EXTERNAL_STORAGE limited to API 28. Display the path or a clear warning in the app. Keep the internal CSV as a fallback if publication fails. Existing raw WAV/luma deletion after the result is recorded is unchanged; do not export the raw recordings or commit user sensor recordings. The displayed OK status is an experimental estimate, not accuracy acceptance.

## Verification and stopping rule

Extend the real synthetic native session integration test to require diagnostic event rows and schema shape while retaining the original numeric assertions. Run the existing full harness CI on the exact candidate before distributing the diagnostic debug APK. Verify actual CI evidence and APK provenance, signature, 16 KB alignment and manifest; no new jobs in parallel. Local formatting and light static analysis are supplemental only; the full exact-SHA gates are authoritative. Historical independent audit FAIL and formal acceptance blockers are retained; no new speculative audit cycle for the diagnostic APK and no release/merge. If build fails, fix only actual blockers within this scope.

Then ask the owner for one stationary six-second capture at 1.5 m on the same route, and the exported CSV (with measured reference and elapsed time). Use it to locate where reference-compatible echo information is lost or mis-associated. The cause and physical accuracy remain unconfirmed; do not claim success or optimize only latency until the cause is understood. ADR-003 remains mandatory: result or explicit failure ready at 6 s total.
