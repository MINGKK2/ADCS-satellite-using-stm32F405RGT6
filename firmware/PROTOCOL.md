# Giao thức STM32F405RGT6 hiện tại

Tài liệu này mô tả **source đang nằm trong worktree**, định danh `AXIS_FRAME_RP_USB_UART_ASCII10_V20` ở [`Core/Inc/telemetry_protocol.h`](Core/Inc/telemetry_protocol.h). Không dùng mô tả V9/V14 trong tài liệu lịch sử làm đặc tả bản này.

## Kết nối và khung telemetry

USART1: PA9 TX, PA10 RX, **115200 baud, 8N1**, mức điện áp logic STM32 3,3 V; nối TX↔RX và GND chung với thiết bị nhận. USB CDC là đường thứ hai, phát cùng nội dung. USART2 PA2/PA3 được dành cho GPS, không phải cổng telemetry. Nguồn: [`Core/Src/usart.c`](Core/Src/usart.c), [`Core/Src/telemetry_protocol.c`](Core/Src/telemetry_protocol.c).

Một bản ghi là **10 số thập phân ASCII**, cách nhau bằng dấu phẩy, kết thúc `\r\n`. Không có header cFE, độ dài nhị phân, checksum hoặc nhãn trường trên đường STM32. Chu kỳ phát mục tiêu 10 ms; đó là lịch gọi trong chương trình, không bảo đảm đường UART nhận đủ 100 bản ghi/s nếu quá tải. Khi TX đang bận, hàng đợi stream giữ bản mới nhất và có thể bỏ bản cũ. Không có số sequence trong CSV.

| Thứ tự | Giá trị | Đơn vị | Định dạng | Điều kiện nguồn dữ liệu |
| --- | --- | --- | --- | --- |
| 1 | Nhiệt độ trung bình BMP280 và AHT30 | °C | 2 chữ số thập phân | Cả hai cảm biến hợp lệ |
| 2 | Áp suất BMP280 | hPa | 2 | BMP280 hợp lệ |
| 3 | Roll | độ | 2 | Tư thế hợp lệ |
| 4 | Pitch | độ | 2 | Tư thế hợp lệ |
| 5 | Yaw | độ | 2 | Tư thế hợp lệ |
| 6 | **Dòng điện INA219** (trường `Voltage` của packet cũ) | A | **4** | INA219 hợp lệ |
| 7 | Độ cao tương đối từ áp suất | m | 2 | Giá trị ước lượng được giữ lại, gốc lúc khởi động |
| 8 | Vĩ độ GPS | độ | 6 | Có fix và tọa độ trong miền hợp lệ |
| 9 | Kinh độ GPS | độ | 6 | Có fix và tọa độ trong miền hợp lệ |
| 10 | **Điện áp bus INA219** (trường `RemainingEnergy` của packet cũ) | V | 2 | INA219 hợp lệ |

Ví dụ về **hình dạng bản ghi**, không phải số đo thực tế: `25.90,1013.25,1.00,2.00,169.00,0.7400,125.50,21.028500,105.854202,7.40\r\n`. Các trường không hợp lệ được định dạng thành `20.00`, `20.0000` hoặc `20.000000` tùy số chữ số; số 20 là giá trị thay thế theo giao thức, **không được xem là phép đo hợp lệ**. Riêng trường độ cao được gửi từ giá trị lưu gần nhất và không có cờ hợp lệ riêng trong CSV. Mã chuyển đổi/kiểm tra nằm trong `TelemetryProtocol_Service()` ở [`Core/Src/telemetry_protocol.c`](Core/Src/telemetry_protocol.c); dữ liệu nguồn và hệ số đơn vị trong [`Core/Inc/telemetry_data.h`](Core/Inc/telemetry_data.h).

## Lệnh đi vào STM32

Mỗi lệnh là một dòng ASCII kết thúc bằng `\n` hoặc `\r\n`. Parser đổi chữ thường thành chữ hoa. Nguồn nhận là USART1 hoặc USB CDC; không cần gửi giá trị mặc định liên tục. Với lệnh dạng nút `=1`, chỉ gửi khi nhấn; `=0` là sự kiện thả nút **không tạo tác động**. `ESTOP=0` không xóa dừng khẩn; phải gửi `ESTOP_CLEAR=1`. Nguồn: [`Core/Src/command_parser.c`](Core/Src/command_parser.c), [`Core/Src/telemetry_uart.c`](Core/Src/telemetry_uart.c), `ProcessUsbCommand()` trong [`Core/Src/main.c`](Core/Src/main.c).

| Tác vụ | Dòng lệnh ví dụ, thêm `\r\n` khi truyền |
| --- | --- |
| Mục tiêu Roll, Pitch, Yaw | `SET_ATTITUDE=0.00,0.00,0.00` |
| Bật/tắt PID Roll, Pitch, Yaw | `PID=1,1,0`; `PID=0,0,0` |
| Đặt mục tiêu Yaw bằng góc hiện tại | `ZERO_YAW=1` |
| Chế độ làm việc | `MODE,WORKING=1` |
| Chế độ dò sáng/charging | `MODE,CHARGING=1` |
| Dừng khẩn | `ESTOP=1` |
| Xóa dừng khẩn, PID vẫn tắt | `ESTOP_CLEAR=1` |
| Hiệu chuẩn IMU | `CAL_GYRO=1` |
| Hiệu chuẩn từ kế | `CAL_MAG=1` |
| Bắt đầu hiệu chuẩn accelerometer 6 mặt | `CAL_ACCEL_START=1` |
| Ghi mẫu cho mặt hiện tại | `CAL_ACCEL_CAPTURE=1` |
| Hủy hiệu chuẩn accelerometer | `CAL_ACCEL_CANCEL=1` |

`SET_ATTITUDE` nhận Roll/Yaw trong khoảng ±180° và Pitch trong khoảng ±89°. `PID=` yêu cầu đúng ba giá trị `0`/`1`, không có khoảng trắng giữa chúng. Mã còn nhận một số cú pháp cũ như `MODE,WORKING` hoặc `PID,ROLL,1`, nhưng bảng trên là dạng nhất quán để GC dùng. USART1 nhận `ESTOP`/`ESTOP=1` bằng đường phát hiện sớm; dòng vẫn phải kết thúc bằng LF. Telemetry TX chỉ phát CSV: `TelemetryProtocol_Event()` trả về 0 nên không trông chờ ACK/NACK trên luồng phát hiện tại. Nếu hệ thống phía Pi dùng cFS/mã hóa, tầng đó thuộc **cầu nối bên ngoài STM32** và cần tài liệu riêng khi source Pi được bổ sung.
