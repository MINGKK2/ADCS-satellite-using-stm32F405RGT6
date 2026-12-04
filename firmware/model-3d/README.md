# Mô hình 3D minh họa CubeSat

**Kích thước danh định của mẫu thử nghiệm do nhóm cung cấp: 150 × 150 × 150 mm (15 × 15 × 15 cm).** Hai tệp [`cubesat-model.json`](cubesat-model.json) và [`cubesat-model.bin`](cubesat-model.bin) là mesh tối ưu để hiển thị, được lưu trong hồ sơ STM32. Metadata của mesh ghi kích thước bao khoảng **153,97 × 173 × 160 mm**; đây là phạm vi hình học của asset 3D, **không phải kích thước danh định của mẫu**. Nguồn ban đầu là các STL lắp ráp do nhóm cung cấp. Màu hiển thị mang tính minh họa. Mô hình gồm các part, trong đó có part của board WeAct STM32F405RGT6.

**Xem mô hình:** từ thư mục gốc repository, chạy:

```powershell
python -m http.server 8765
```

Sau đó mở `http://localhost:8765/firmware/model-3d/` trên trình duyệt. Trang [`index.html`](index.html) cho phép xoay, phóng to, đặt lại góc nhìn, ẩn trục và nhìn xuyên vỏ. Thư viện Three.js được đặt kèm trong `vendor/`, nên không cần CDN. Không mở bằng `file://` vì trình duyệt sẽ chặn `fetch()` tệp JSON/BIN.

**Giới hạn:** hai tệp này không phải STEP/STL nguồn hoặc CAD có ràng buộc lắp ráp. Repository hiện chưa có STL/STEP gốc, bản vẽ dung sai, lỗ bắt vít hoặc xác nhận kích thước thực. Không dùng mesh này trực tiếp để gia công hay in 3D mà không lấy lại file CAD từ nhóm cơ khí và kiểm tra kích thước.
