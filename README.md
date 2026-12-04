# ADCS CubeSat — STM32F405RGT6

Repository được chia theo ba phần để ba nhóm có thể công bố độc lập. **Đợt này chỉ hoàn thiện tài liệu và mã STM32**. Hai thư mục Ground Control và Raspberry Pi 3B là khung tiếp nhận; chưa chứa source của hai hệ đó.

| Phần | Thư mục | Tình trạng |
| --- | --- | --- |
| Vi điều khiển ADCS | [`firmware/`](firmware/README.md) | Source STM32CubeIDE, tài liệu, sơ đồ nối module và dữ liệu mô hình 3D |
| Trạm mặt đất | [`ground-control/`](ground-control/README.md) | Khung bàn giao, chưa nhập source GC |
| Máy tính vệ tinh | [`raspberry-pi-3b/`](raspberry-pi-3b/README.md) | Khung bàn giao, chưa nhập source Pi/cFS |

STM32 đọc IMU, từ kế, cảm biến môi trường, điện và bốn quang trở; ước lượng tư thế bằng EKF, điều khiển ba bánh phản ứng và phát telemetry qua USB CDC/USART1. Chi tiết bản source hiện tại, pin, cách build và nạp, giao thức điều khiển nằm ở [trang STM32](firmware/README.md).

Các thư mục cũ `viewer/`, `radio/`, `docs/`, `tests/`, `tools/`, `artifacts/` vẫn giữ nguyên để không làm gãy đường dẫn và lịch sử kiểm thử. **`viewer/` không phải source Ground Control mới; `radio/` không phải source Pi 3B.** Nhiều tài liệu và artifact ở đó thuộc các phiên bản trước, xem nhãn phiên bản trước khi sử dụng. Bản README V14 trước đây được lưu trong [`docs/history/README-V14-20261119.md`](docs/history/README-V14-20261119.md).

## Phạm vi công bố và đóng góp

- Tài liệu STM32 mô tả source được rà soát trong đợt cập nhật này; kiểm tra commit đang checkout và artifact build trước khi dùng. Tài liệu không tự nhận đó là một release đã nạp trên phần cứng.
- Sơ đồ điện trong `firmware/hardware/wiring/` là **bản vẽ nối module để báo cáo**, chưa phải PCB/schematic chế tạo đã thẩm định. Mô hình 3D là mesh hiển thị, không phải file CAD có thể sản xuất.
- Người phụ trách GC và Pi sẽ thêm source vào đúng thư mục của mình sau; xem checklist trong từng README. Không copy code GC/Pi từ máy cá nhân vào repository trong đợt này.

## Bắt đầu

1. Đọc [hướng dẫn STM32](firmware/README.md) và [sơ đồ chân/phần cứng](firmware/hardware/README.md).
2. Import `firmware/` vào STM32CubeIDE; build theo [BUILD-AND-FLASH.md](firmware/BUILD-AND-FLASH.md).
3. Đối chiếu [giao thức CSV và lệnh](firmware/PROTOCOL.md) với thiết bị nhận trước khi chạy motor.
