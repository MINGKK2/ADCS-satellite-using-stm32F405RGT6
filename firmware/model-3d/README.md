# Mô hình 3D minh họa CubeSat

Hai tệp [`cubesat-model.json`](cubesat-model.json) và [`cubesat-model.bin`](cubesat-model.bin) là **mesh tối ưu để hiển thị**, được lưu trong hồ sơ STM32. Metadata ghi kích thước khoảng **153,97 × 173 × 160 mm**, đơn vị mm, nguồn ban đầu là các STL lắp ráp do nhóm cung cấp. Màu hiển thị mang tính minh họa. Mô hình gồm các part, trong đó có part của board WeAct STM32F405RGT6.

Định dạng JSON + BIN này là asset cho ứng dụng dựng hình; cần một viewer hỗ trợ cấu trúc mesh này để xem tương tác. Ứng dụng viewer thử nghiệm cũ đã được dọn khỏi repository trong đợt phân tách STM32/GC/Pi, nên hồ sơ này hiện cung cấp **dữ liệu mô hình**, chưa cung cấp trình xem độc lập.

**Giới hạn:** hai tệp này không phải STEP/STL nguồn hoặc CAD có ràng buộc lắp ráp. Repository hiện chưa có STL/STEP gốc, bản vẽ dung sai, lỗ bắt vít hoặc xác nhận kích thước thực. Không dùng mesh này trực tiếp để gia công hay in 3D mà không lấy lại file CAD từ nhóm cơ khí và kiểm tra kích thước.
