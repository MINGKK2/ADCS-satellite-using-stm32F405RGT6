# Firmware ADCS — STM32F405RGT6

Đây là phần **source STM32** của dự án. STM32F405RGT6 đọc cảm biến, ước lượng Roll/Pitch/Yaw, điều khiển ba motor bánh phản ứng và truyền dữ liệu về thiết bị nhận. Mã ứng dụng nằm trong `Core/`, thư viện HAL/CMSIS và USB CDC nằm trong `Drivers/`, `Middlewares/`, `USB_DEVICE/`. Dự án mở trực tiếp bằng STM32CubeIDE qua `.project`/`.cproject`; `STM32CubeIDE.ioc` là cấu hình CubeMX nền, còn một số ngoại vi được cấu hình bằng tay trong source.

**Phiên bản mô tả:** `TELEMETRY_FIRMWARE_ID = AXIS_FRAME_RP_USB_UART_ASCII10_V20` trong [`Core/Inc/telemetry_protocol.h`](Core/Inc/telemetry_protocol.h). Tài liệu này không thay thế xác minh trên board.

## Dẫn đường

| Nội dung | Tài liệu/tệp |
| --- | --- |
| Sơ đồ khối và code flow | [BLOCK-DIAGRAM.md](BLOCK-DIAGRAM.md) |
| Sơ đồ nối module, pin và nguồn | [hardware/README.md](hardware/README.md) |
| Sheet linh kiện | [hardware/BOM.xlsx](hardware/BOM.xlsx) · [ghi chú](hardware/BOM.md) |
| Build, nạp DFU, bảo toàn hiệu chuẩn | [BUILD-AND-FLASH.md](BUILD-AND-FLASH.md) |
| Telemetry CSV và lệnh điều khiển | [PROTOCOL.md](PROTOCOL.md) |
| Mô hình 3D minh họa | [Mở trang xem 3D](model-3d/index.html) · [hướng dẫn](model-3d/README.md) |
| Logic bốn quang trở CHARGING | [SUN-TRACKER-CHARGING.md](SUN-TRACKER-CHARGING.md) |

## Cấu trúc source

```text
firmware/
├─ .project, .cproject, STM32CubeIDE.ioc    Dự án CubeIDE/CubeMX
├─ Core/
│  ├─ Src/main.c                            Khởi tạo, cảm biến, EKF, PID, vòng lặp
│  ├─ Src/command_parser.c                  Ghép dòng và phân loại lệnh ASCII
│  ├─ Src/telemetry_protocol.c              Định dạng CSV 10 trường
│  ├─ Src/telemetry_uart.c                  USART1 DMA RX/TX, ESTOP khẩn
│  ├─ Src/usart.c                           USART1 và USART2/GPS
│  ├─ Src/gps_uart.c, gps_receiver.c        Nhận/giải mã GPS
│  ├─ Src/calibration_store.c               Nhật ký hiệu chuẩn trong Flash
│  └─ Inc/                                Header của các module
├─ USB_DEVICE/, Drivers/, Middlewares/     USB CDC, HAL/CMSIS
├─ STM32F405RGTX_FLASH_CAL.ld             Linker chừa sector hiệu chuẩn
├─ hardware/wiring/                       2 bản vẽ nối module PNG
└─ model-3d/                             Mesh CubeSat dùng để minh họa
```

`Core/Src/main.c` thực hiện phần lớn logic ứng dụng. `TelemetryProtocol_Service()` trong `telemetry_protocol.c` phát cùng một dòng CSV qua USART1 và USB CDC; `CommandParser_Feed()` nhận lệnh ASCII. Các bản V4–V14 còn trong lịch sử Git không phải đặc tả giao thức hiện tại.

Full build Debug với `tools/build-stable.ps1` đã chạy thành công khi soạn tài liệu. [`tools/test-firmware.ps1`](../tools/test-firmware.ps1) chạy các ca kiểm thử host còn phù hợp với source hiện tại và kiểm tra ELF khi đã build. Bộ test V14 không còn trong cây tệp hiện tại; chưa có phép thử phần cứng trong đợt này.

## Chức năng hiện có trong mã

- IMU MPU6050/MPU6500 và từ kế GY‑511 cung cấp dữ liệu cho bộ ước lượng quaternion/EKF; Roll/Pitch/Yaw được cập nhật trong vòng điều khiển 5 ms. Bộ PID xuất PWM/chiều cho ba trục, có encoder một kênh và ESTOP.
- BMP280 đo áp suất/nhiệt độ, AHT30 đo nhiệt độ/độ ẩm, INA219 đo dòng/điện áp. Nhiệt độ telemetry là trung bình BMP280 và AHT30 khi cả hai hợp lệ. Độ cao tương đối lấy từ ước lượng áp suất đã lưu.
- Bốn quang trở PC0–PC3 phục vụ `MODE,CHARGING`; sáng hơn làm ADC giảm theo cấu hình hiện tại. Chế độ này cập nhật đồng thời mục tiêu Roll/Pitch; Yaw không dò sáng.
- USART1 115200 8N1 và USB CDC gửi telemetry ASCII; USART2 dành cho GPS trong source hiện tại. Các lệnh điều khiển đi qua parser, không chạy theo chu kỳ khi không nhận lệnh.

## Phạm vi kiểm chứng

Source, ảnh nối module và mesh 3D được đặt cạnh nhau để nhóm khác dễ đọc, nhưng **không suy ra mạch đã được nghiệm thu**. Đặc biệt, `.ioc` chưa liệt kê toàn bộ ngoại vi cấu hình thủ công trong `main.c`/`usart.c`; khi mở CubeMX, không ghi đè code ứng dụng mà chưa so diff. Bản build/nạp nào được dùng thực tế cần ghi commit, checksum artifact, board, nguồn cấp và kết quả đo trong release tương ứng.
