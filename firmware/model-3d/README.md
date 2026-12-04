# Mô hình 3D minh họa CubeSat

Hai tệp [`cubesat-model.json`](cubesat-model.json) và [`cubesat-model.bin`](cubesat-model.bin) là **mesh tối ưu để hiển thị**, được sao lưu từ `viewer/assets/cubesat/`. Metadata ghi kích thước khoảng **153,97 × 173 × 160 mm**, đơn vị mm, nguồn ban đầu là các STL lắp ráp do nhóm cung cấp. Màu hiển thị mang tính minh họa. Mô hình gồm các part, trong đó có part của board WeAct STM32F405RGT6.

Để xem mô hình xoay theo telemetry, mở viewer hiện có tại [`../../viewer/attitude-viewer.html`](../../viewer/attitude-viewer.html) qua local HTTP server theo hướng dẫn [`../../viewer/README.md`](../../viewer/README.md). Viewer dùng bản asset tương ứng trong `viewer/assets/cubesat/`; bản sao ở đây giúp nhóm STM32 quản lý hồ sơ 3D của mình.

**Giới hạn:** hai tệp này không phải STEP/STL nguồn hoặc CAD có ràng buộc lắp ráp. Repository hiện chưa có STL/STEP gốc, bản vẽ dung sai, lỗ bắt vít hoặc xác nhận kích thước thực. Không dùng mesh này trực tiếp để gia công hay in 3D mà không lấy lại file CAD từ nhóm cơ khí và kiểm tra kích thước.
