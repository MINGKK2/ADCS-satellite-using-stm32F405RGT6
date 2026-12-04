# Raspberry Pi 3B — khu vực chờ source

Thư mục này dành cho nhóm phụ trách phần chạy trên Raspberry Pi 3B, gồm cầu nối truyền thông và các app cFS nếu thực sự nằm trong bản triển khai. **Chưa đưa source Pi, service file hoặc khóa mã hóa vào đợt công bố STM32 này.** Mã ESP/radio thử nghiệm cũ đã được dọn khỏi cây tệp hiện tại.

Khi nhận source, người phụ trách bổ sung:

1. Mã nguồn, danh sách gói, kiến trúc tiến trình/cFS app, lệnh build/run, phiên bản Raspberry Pi OS và cấu hình phần cứng UART/USB thực tế.
2. File systemd mẫu, biến môi trường mẫu, đường dẫn thiết bị, cách cài đặt, chạy/dừng, xem log và khôi phục sau reboot. Dùng placeholder cho IP/host; không hard-code địa chỉ của một mạng cá nhân làm mặc định bắt buộc.
3. Đặc tả đường GC ↔ Pi: UDP port, frame, xác thực/mã hóa, quản lý nonce/khóa, lệnh camera và phản hồi lỗi. Chỉ mô tả những cơ chế có trong source bàn giao.
4. Đặc tả đường Pi ↔ STM32, ánh xạ lệnh và telemetry, phép thử xuyên suốt cùng phiên bản firmware tương thích theo [`firmware/PROTOCOL.md`](../firmware/PROTOCOL.md).
5. Sơ đồ khối, sơ đồ nối GPIO UART/nguồn/GND, ảnh lắp đặt, log kiểm thử và giấy phép thành phần.

Đề xuất đặt source trong `raspberry-pi-3b/src/`, cấu hình mẫu trong `raspberry-pi-3b/config/`, tài liệu trong `raspberry-pi-3b/docs/`; nhóm Pi quyết định layout cuối khi nhập mã.
