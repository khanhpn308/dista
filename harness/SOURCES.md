# Dista Authoritative Source Register (Verified 2026-12-23)

All rules and skills derive from official engineering documentation and Dista's canonical proposal (`docs/spec/dista_proposal.md`). Freeze versions in `harness/profile.json` and `android/gradle/libs.versions.toml`.

## 1. Google Antigravity Customizations
- Antigravity Rules (`AGENTS.md`, `.agents/rules/*.md` with `always_on`/`glob`/`model_decision`): https://antigravity.google/docs/rules/
- Antigravity Skills (`.agents/skills/<name>/SKILL.md` + `scripts/`, `references/`): https://antigravity.google/docs/skills/
- Antigravity Lifecycle Hooks (`.agents/hooks.json` `PreToolUse`/`PostToolUse` protojson contract): built-in `agy-customizations/docs/hooks.md`
- Official Android Skills Repository: https://github.com/android/skills & https://developer.android.com/tools/agents/android-skills

## 2. Android Toolchain, Kotlin & Security (Pragmatic MASVS)
- AGP 9.x Release Notes & Compatibility Matrix (AGP 9.5 + Gradle 9.6.0 + Built-in Kotlin): https://developer.android.com/build/releases/gradle-plugin
- Built-in Kotlin Migration: https://developer.android.com/build/migrate-to-built-in-kotlin
- Gradle Compatibility Matrix & Wrapper SHA-256 Verification: https://docs.gradle.org/current/userguide/gradle_wrapper.html
- Android NDK Downloads (NDK r29 LTS `29.0.14206865`): https://developer.android.com/ndk/downloads
- Support 16 KB Page Sizes (`check_elf_alignment.sh`, `zipalign -P 16`, `llvm-objdump`): https://developer.android.com/guide/practices/page-sizes
- Kotlin Coding Conventions: https://kotlinlang.org/docs/coding-conventions.html
- Jetpack Compose Architecture & Testing: https://developer.android.com/develop/ui/compose/architecture
- Detekt 2.0 (Kotlin Analysis API, Gradle 9 / AGP 9): https://detekt.dev/
- OWASP MASVS (scoped to **MASVS-PLATFORM** & **MASVS-PRIVACY**): https://mas.owasp.org/MASVS/

## 3. Oboe Audio, Camera2, IMU & Clock Synchronization (ADR-001)
- Google Oboe (`com.google.oboe:oboe:1.11.2` Prefab AAR): https://github.com/google/oboe
  - Getting Started (Prefab): https://github.com/google/oboe/blob/main/docs/GettingStarted.md
  - Full Guide: https://github.com/google/oboe/blob/main/docs/FullGuide.md
  - TechNote — How to Avoid Crashes: https://github.com/google/oboe/wiki/TechNote_HowToAvoidCrashes
  - TechNote — Glitches: https://github.com/google/oboe/wiki/TechNote_Glitches
- Android Low-Latency Audio Guide: https://developer.android.com/games/sdk/oboe/low-latency-audio
- Android Camera2 (`SENSOR_INFO_TIMESTAMP_SOURCE`, `LENS_INTRINSIC_CALIBRATION`, `LENS_DISTORTION`): https://developer.android.com/reference/android/hardware/camera2/CameraCharacteristics
- Android NDK Camera & Media (`AImageReader`): https://developer.android.com/ndk/reference/group/media
- Android NDK Sensor (`ASensorManager`, `CLOCK_BOOTTIME`): https://developer.android.com/ndk/reference/group/sensor
- `HIGH_SAMPLING_RATE_SENSORS` (API 31+): https://developer.android.com/reference/android/Manifest.permission#HIGH_SAMPLING_RATE_SENSORS

## 4. C++17, JNI, Numerical Linear Algebra & FFT
- C++ Core Guidelines (adapted to C++17): https://isocpp.github.io/CppCoreGuidelines/CppCoreGuidelines
- Android JNI Tips: https://developer.android.com/ndk/guides/jni-tips
- Android HWASan / Sanitizers: https://developer.android.com/ndk/guides/hwasan
- Eigen (`5.0.1` header-only): https://gitlab.com/libeigen/eigen
- PFFFT (ARM64 NEON + CMake fork): https://github.com/marton78/pffft
- GoogleTest (`v1.18.0`, C++17): https://github.com/google/googletest
- Clang-Tidy & Clang-Format (`23.1.8`): https://clang.llvm.org/extra/clang-tidy/

## 5. Academic & Mathematical Ground Truth (Proposal §IV)
- **Active Sonar & Acoustics:** Allen & Berkley (1979) Image Method; Knapp & Carter (1976) GCC; Peng et al. (2007) BeepBeep; Dokmanić et al. (2013); Wang et al. (2016) LLAP; Yun et al. (2017) Strata; Richards (2022) Radar Signal Processing.
- **Vision & VIO:** Lucas & Kanade (1981); Baker & Matthews (2004) IC-KLT; Longuet-Higgins & Prazdny (1980); Forster et al. (2016) On-Manifold Preintegration; Qin et al. (2018) VINS-Mono.
- **Lie Groups, SWF & Estimation:** Solà et al. (2018/2021) Micro Lie Theory; Dellaert & Kaess (2017) Factor Graphs; Hesch et al. (2014) FEJ Consistency; Barfoot (2024) State Estimation for Robotics; Kay (1993) Estimation Theory.

## 6. Pinned Upstream Android Skills (Installed via `android skills add`)
- **Installed Core (pinned in `.agents/skills/`):**
  - `android-jni-security`
  - `android-permissions-security`
  - `testing-setup`
- **Installed via Antigravity Plugin (`android-cli-plugin`):** `android-cli`, `android-device-hub`, `compose-preview`.
- **Deferred until Stage 2–4:** `android-profiler`, `anr-audit-and-fix`, `jetpack-compose-performance`, `r8-analyzer`.
- **Excluded by design:** `camerax` (Dista uses direct Camera2 API), `agp-9-upgrade` (greenfield AGP 9.5).
