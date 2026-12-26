# Dista — Handoff cho agent local (2026-12-26)

**Ưu tiên: build APK debug chẩn đoán ngay trên máy local, không chờ FullHarness/CI.** Owner tiếp quản thực thi local; không chạy thêm job CI, không mở vòng audit mới. Đây không phải Release, Stage 4 accepted hay xác nhận độ chính xác vật lý.

## 1. Source và trạng thái chính xác

- Repository: `khanhpn308/dista`, nhánh `feat/module-c-swf-backend`.
- Candidate chẩn đoán: `38c6fc7fe1bdae000b9c71d53d36a78cf9f4836c`, tree `5c44b22474746226d2eee806c86e706356c0bab4`. Handoff là commit docs-only kế tiếp; source vẫn đúng tree phần code của candidate.
- [Plan diagnostics](PLAN_module_cd_diagnostics.md); [checkpoint](CHECKPOINT.md); [experiment report](module_cd_device_experiment_report.md); [ADR-003: 6 s online](adr/ADR-003-six-second-online-measurement.md); [AGENTS.md](../AGENTS.md).
- Run #9 ID 51968150899, job 160676643838, tại thời điểm handoff đang chạy gate 12 (full harness), chưa có artifact. Không chờ hoặc rerun; bỏ qua CI cho việc giao diagnostic APK trực tiếp theo yêu cầu mới của owner. Không tuyên bố CI PASS khi chưa có bằng chứng.
- Local cloud: đã khôi phục source và kiểm tra Git tree đúng `5c44b22474746226d2eee806c86e706356c0bab4`. Đã tìm đúng SDK/NDK và dependencies pinned. Build `:app:assembleDebug` ban đầu bị chặn resolve plugin AGP 9.5.0 do đường proxy/truststore; sau khi cấu hình CA của môi trường, AGP và các plugin/dependency bắt đầu tải, đến configure project :app. Owner yêu cầu tiếp quản nên build cloud đã dừng (exit 130), **chưa có APK mới**. Không có bằng chứng compilation/test hoàn tất. Changed-source clang-format/KtLint và Detekt light trước đó qua; full harness không được coi là PASS.
- Tạm dừng task tự động Dista APK chẩn đoán C+D để tránh sửa nhánh cạnh tranh agent local. Run #9 đã tồn tại, không tạo run khác hoặc thay đổi workflow. Không merge main/publish release.

## 2. Build thẳng APK trước (máy local Windows)

Ở repo local, kiểm tra trạng thái sạch; không reset, ghi đè thay đổi của owner hay force-push.

```powershell
git status --short
git fetch origin feat/module-c-swf-backend
git switch feat/module-c-swf-backend
git pull --ff-only origin feat/module-c-swf-backend
git log -3 --oneline
git diff --stat 38c6fc7fe1bdae000b9c71d53d36a78cf9f4836c HEAD
```

Diff từ candidate đến HEAD chỉ được là docs-only handoff (nếu có thay đổi source mới, xác minh với owner trước). Đọc AGENTS.md và plan; dùng đúng phiên bản trong `harness/profile.json` và version catalog. Android JDK 21, Gradle wrapper 9.6.0, AGP 9.5.0, compile/target SDK 37 (`platforms;android-37.0`), Build Tools 36.0.0, NDK 29.0.14206865, CMake 3.31.6, ABI arm64-v8a, Oboe 1.11.2. Nếu thiếu SDK, cài đúng pin bằng SDK Manager, cấu hình ANDROID_HOME hoặc local.properties (không commit local.properties). Không hạ pin/gate/tolerance/sanitizer để vượt lỗi build.

```powershell
cd android
.\gradlew.bat :app:assembleDebug
Get-FileHash .\app\build\outputs\apk\debug\app-debug.apk -Algorithm SHA256
```

APK: `android/app/build/outputs/apk/debug/app-debug.apk`. Copy với tên **Dista-Module-CD-Diagnostics.apk**. Xác minh APK thật, manifest có package com.dista.logger, debug signature, 16KB alignment và native libs arm64-v8a; dùng `apksigner verify --verbose --print-certs` và `zipalign -c -P 16 -v 4` từ Build Tools 36.0.0. Ghi SHA source, APK SHA-256, build result và các kiểm tra thực tế vào checkpoint. Nếu build FAIL, chỉ sửa lỗi cản build/tích hợp thật trong scope plan, không audit mới, không tự tạo CI. Không gửi APK Logger Run #5 hoặc APK Run #8 cũ. Debug signing key local có thể khác CI; nếu cài đè báo signature mismatch, cần owner quyết định trước khi gỡ bản cũ (gỡ sẽ xóa dữ liệu app nội bộ).

## 3. Vì sao chẩn đoán

Run #8 attempt 2, source `d4dcb61bb9adfef92c50a2978102d76a0f99ec03`: CI 13 gates/16 commands/159 tests PASS, nhưng đo thật FAIL. Điện thoại đứng im trên tripod, bottom speaker/bottom mic.

| Khoảng cách thật (m) | App (m) | Xử lý sau STOP (s) |
| ---: | ---: | ---: |
| 0.500 | 0.507 | ~480 |
| 1.000 | 0.570 | 333 |
| 1.500 | 0.562 | 323 |
| 2.000 | 0.568 | 220 |

Ba điểm từ 1–2 m bị khóa gần 0.567 m; sigma 0.003 m không phải độ chính xác. Root cause chưa xác nhận. Owner từng quan sát đỉnh echo đúng ở thí nghiệm cũ (chưa chứng minh tương đương pipeline hiện tại). Không giả lập kết quả, không vội chỉnh calibration, ngưỡng/gate hoặc bỏ optical flow để che lỗi.

## 4. Source chẩn đoán đã có

- `native-core/src/measurement/session_measurement.cpp`: MeasureSession chạy native A+B+C từ dữ liệu thật Module D; trace CSV echo candidates TOF/PSR, direct path, lag, bootstrap, keyframe association/gating, fused range/sigma, native timing, summary. Chỉ bổ sung quan sát, không thay phương trình/thuật toán.
- `native-core/src/swf/swf_backend.cpp`, `native-core/include/dista/swf/swf_types.hpp`: chỉ thêm index ứng viên được nhận để trace.
- `android/app/src/main/cpp/jni/session_measurement_jni.cpp`, `.../platform/session/NativeSessionMeasurement.kt`: chuyển file descriptor CSV và cờ ghi.
- `android/app/src/main/java/com/dista/logger/platform/session/MeasurementDiagnostics.kt`: xuất CSV nhỏ vào thư mục công khai **Download/Dista-Diagnostics/** qua MediaStore Downloads (API 29+); Android 9 dùng quyền ghi giới hạn maxSdk 28. Không Android/data, không lưu bản WAV/ảnh thô vào shared storage; giữ cleanup WAV/luma như trước. Khi không xuất được, báo warning; CSV nội bộ là backup. Chưa kiểm chứng lưu trên thiết bị thật.
- `SessionCoordinator.kt`, `LoggerScreen.kt`, `MainActivity.kt`, manifest: xuất file và hiển thị đường dẫn, cấp quyền legacy phù hợp.
- `native-core/tests/session_measurement_test.cpp`: bổ sung kiểm tra schema/event CSV, giữ nguyên numeric assertions.

## 5. Một lần đo để khoanh vùng lỗi

Sau khi APK local build thật: cài, đặt điện thoại đứng im hướng tường, 1.5 m bằng thước, bottom speaker/bottom mic. START thu đúng 6 s, đợi xử lý hoàn tất. Lấy CSV trong quản lý file `Download/Dista-Diagnostics/` và báo thời gian sau STOP. Không lặp lại thu thập dữ liệu rộng hay thí nghiệm Logger cũ. So sánh toàn bộ candidate TOF/distance với đỉnh khoảng 1.5 m theo geometry/delay convention, rồi bootstrap selected index, packet timestamp, accepted SWF candidate, fused range và timings A/B/C. Chỉ kết luận khi có CSV thật.

## 6. Mục tiêu tiếp theo, chưa hoàn tất

1. Chẩn đoán/fix accuracy dựa trên evidence; physical FAIL, không đóng branch như đã đạt.
2. Sau khi có độ chính xác phù hợp: kiến trúc online A+B+C xử lý đồng thời Module D capture trong đúng 6 s; **kết quả sẵn tại STOP**, không batch xử lý kéo dài, không thêm ngân sách 5 s sau STOP. ADR-003 bắt buộc.
3. Giữ historical independent audit FAIL, full MC pending, formal Stage 4/physical acceptance BLOCKED. Build debug thành công không thay các trạng thái này.
