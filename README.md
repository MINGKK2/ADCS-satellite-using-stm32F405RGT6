# ADCS CubeSat — STM32F405RGT6

Repository được chia theo ba phần để các nhóm có thể công bố độc lập. Phần STM32 đã có source và tài liệu; phần Raspberry Pi 3B đã nhận snapshot cFS; phần Ground Control đã có source ứng dụng từ bản ZIP do nhóm cung cấp.

| Phần | Thư mục | Tình trạng |
| --- | --- | --- |
| Vi điều khiển ADCS | [`firmware/`](firmware/README.md) | Source STM32CubeIDE, tài liệu, sơ đồ nối module và dữ liệu mô hình 3D |
| Trạm mặt đất | [`ground-control/`](ground-control/README.md) | Đã nhập source GC, giao diện web và script chạy/mô phỏng; chưa kiểm thử cùng Pi/cFS hiện tại |
| Máy tính vệ tinh | [`raspberry-pi-3b/`](raspberry-pi-3b/README.md) | Đã nhập snapshot source cFS vào `CFS/`; phần cấu hình và triển khai Pi cần xác minh |

STM32 đọc IMU, từ kế, cảm biến môi trường, điện và bốn quang trở; ước lượng tư thế bằng EKF, điều khiển ba bánh phản ứng và phát telemetry qua USB CDC/USART1. Chi tiết bản source hiện tại, pin, cách build và nạp, giao thức điều khiển nằm ở [trang STM32](firmware/README.md).

Mô hình CubeSat có [trang xem 3D](firmware/model-3d/index.html) và [hướng dẫn mở bằng local HTTP server](firmware/model-3d/README.md).

Ở gốc repository có `firmware/`, `ground-control/`, `raspberry-pi-3b/`, cùng `tools/` và `tests/` phục vụ firmware. Ground Control và cFS trên Pi là hai bản source do nhóm cung cấp; cần kiểm tra tích hợp với phần cứng và mạng thực tế. Các bản build và tài liệu phiên bản cũ đã được dọn khỏi cây tệp hiện tại; nếu cần nghiên cứu lịch sử, xem commit Git trước đợt dọn dẹp.

## Phạm vi công bố và đóng góp

- Tài liệu STM32 mô tả source được rà soát trong đợt cập nhật này; kiểm tra commit đang checkout và artifact build trước khi dùng. Tài liệu không tự nhận đó là một release đã nạp trên phần cứng.
- Sơ đồ điện trong `firmware/hardware/wiring/` là **bản vẽ nối module để báo cáo**, chưa phải PCB/schematic chế tạo đã thẩm định. Mô hình 3D là mesh hiển thị, không phải file CAD có thể sản xuất.
- Người phụ trách GC cần kiểm thử source trong `ground-control/` với Pi/cFS. Người phụ trách Pi cần bổ sung cấu hình triển khai và kiểm tra snapshot cFS trong `raspberry-pi-3b/CFS/`; xem README của từng phần.

## Bắt đầu

1. Đọc [hướng dẫn STM32](firmware/README.md) và [sơ đồ chân/phần cứng](firmware/hardware/README.md).
2. Import `firmware/` vào STM32CubeIDE; build theo [BUILD-AND-FLASH.md](firmware/BUILD-AND-FLASH.md).
3. Đối chiếu [giao thức CSV và lệnh](firmware/PROTOCOL.md) với thiết bị nhận trước khi chạy motor.
