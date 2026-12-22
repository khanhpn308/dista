---
trigger: glob
globs: "**/build.gradle*, **/libs.versions.toml, **/gradle-wrapper.properties, **/.github/**, **/harness/**, **/.agents/**"
description: "Build toolchain pins, 16 KB ELF page alignment, Android privacy/platform security, and CI/harness integrity."
---
# 50-build-ci-security

## Toolchain & Dependency Pinning
- Pin all Android/Gradle/Kotlin/Compose/Oboe versions in `android/gradle/libs.versions.toml` and mirror them accurately in `harness/profile.json`. Forbid dynamic versions (`+`, `latest`, `SNAPSHOT`).
- Use AGP 9.x built-in Kotlin (do not apply legacy `org.jetbrains.kotlin.android`). Keep `minSdk = 28`, `compileSdk = 37`, `targetSdk = 37`, `arm64-v8a` primary ABI, Oboe Prefab AAR with `-DANDROID_STL=c++_shared`, and NDK r29 LTS (`29.0.14206865`).
- Pin `distributionSha256Sum` in `gradle-wrapper.properties` and verify the wrapper JAR in CI.
- Pin Python dependencies in `research/pyproject.toml` + lockfile; pin C++ third-party libraries (Eigen, `marton78/pffft`, GoogleTest) to explicit releases or full commit SHAs.

## 16 KB Page-Size Native Packaging
- Every native `.so` packaged into debug/release APKs (`lib/arm64-v8a/` and any `x86_64`) MUST pass 16 KB ELF segment alignment (`LOAD` align `2**14` = 16384) and 16 KB zip alignment (`zipalign -c -P 16 -v 4`). Verified automatically by the `elf_16kb` gate.

## Pragmatic Mobile Security & Privacy (OWASP MASVS-PLATFORM & MASVS-PRIVACY)
- Request only minimum permissions strictly needed by Dista (`RECORD_AUDIO`, `CAMERA`, `HIGH_SAMPLING_RATE_SENSORS`); gracefully handle runtime denial and revocation.
- Do not export Android components (`android:exported="false"`) unless explicitly required (launcher `Activity` only).
- Raw microphone audio and camera frames are sensitive user data: never persist outside explicit Stage 2 Logger sessions initiated by the user, never transmit over the network, and never upload raw recordings to Git or CI artifacts.

## CI & Harness Integrity
- Pin every GitHub Action (`uses: owner/repo@<40-char-SHA>`) to a reviewed full commit SHA; enforce least-privilege `permissions: { contents: read }`; never use `pull_request_target` on untrusted PR code.
- Any modification to `.agents/`, `harness/`, `.clang-tidy`, `detekt.yml`, or `.github/workflows/` is **Tier 2** and requires explicit owner review; never weaken checks to mask regressions.
