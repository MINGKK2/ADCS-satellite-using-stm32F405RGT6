# Sơ đồ khối và luồng chương trình

Sơ đồ dưới đây mô tả **STM32F405RGT6 trực tiếp thu thập cảm biến và điều khiển motor**. Không có một “Sensor App” chạy riêng trên STM32. GC/Pi là thiết bị ngoài phạm vi source của phần này.

```mermaid
flowchart LR
  I[MPU6050/MPU6500<br/>Gyro + Accel] --> MCU[STM32F405RGT6]
  M[GY-511<br/>Magnetometer] --> MCU
  E[BMP280 + AHT30<br/>Pressure + Temperature] --> MCU
  P[INA219<br/>Current + Bus Voltage] --> MCU
  L[4 quang trở<br/>PC0–PC3] --> MCU
  G[GPS<br/>USART2] --> MCU
  ENC[Encoder 3 trục] --> MCU
  MCU --> D[3 driver motor<br/>PWM + direction]
  D --> W[Reaction wheels<br/>Roll / Pitch / Yaw]
  MCU <-->|USART1 115200<br/>ASCII CSV + lệnh| EXT[Thiết bị telemetry ngoài]
  MCU <-->|USB CDC<br/>ASCII CSV + lệnh| PC[Máy tính]
```

## Từ khởi động đến điều khiển

[`main()`](Core/Src/main.c) gọi HAL/clock, GPIO, I²C1, USB CDC; sau đó khởi tạo motor/encoder, DMA, USART1, parser, telemetry, USART2/GPS và ADC bốn quang trở. Tiếp theo mã phục hồi bus I²C, khởi tạo IMU/từ kế, nạp hiệu chuẩn Flash, rồi khởi tạo BMP280, INA219, AHT30. Bộ ước lượng chỉ bắt đầu khi IMU khởi tạo thành công. Nguồn đối chiếu: `Core/Src/main.c` quanh `main()`, `Fusion_CalibrateAndStart()`.

```mermaid
flowchart TD
  A[Boot + HAL/Clock] --> B[GPIO, I2C, USB, motor/encoder]
  B --> C[DMA, USART1/2, parser, telemetry, ADC]
  C --> D[Khởi tạo cảm biến + nạp hiệu chuẩn]
  D --> LOOP{{Vòng lặp chính}}
  LOOP --> RX[Đọc lệnh/ESTOP từ UART và USB]
  RX --> FAST[5 ms: đọc IMU → EKF → PID → PWM]
  FAST --> SLOW[Đọc từ kế, encoder, BMP280, INA219, AHT30, quang trở theo lịch]
  SLOW --> TX[10 ms: đóng gói 10 giá trị CSV → USART1 + USB]
  TX --> LOOP
```

Các mốc trên là chu kỳ **mục tiêu trong mã**, không phải phép đo thời gian thực trên board: điều khiển 5 ms, từ kế 20 ms, encoder 50 ms, quang trở 50 ms, INA219 100 ms, BMP280 200 ms, AHT30 2000 ms, telemetry 10 ms. Khi một tác vụ trễ hoặc cảm biến lỗi, tốc độ thực có thể khác. Hằng số nằm trong `Core/Src/main.c` (`CONTROL_PERIOD_MS`, `MAG_UPDATE_PERIOD_MS`, v.v.) và `Core/Inc/telemetry_protocol.h`.

Đường dữ liệu chính là **IMU/từ kế → hiệu chuẩn và đổi hệ trục → EKF quaternion → góc/tốc độ → PID → PWM + chiều motor**. Cảm biến môi trường, GPS và INA219 bổ sung telemetry, không được mặc định là đầu vào của EKF. `MODE,CHARGING` dùng quang trở để cập nhật mục tiêu Roll/Pitch rồi đi qua PID hiện có. `ESTOP` chặn đầu ra motor và được nhận sớm ở luồng USART1.

Chi tiết EKF cần đọc theo `AttitudeEKF_Init`, `AttitudeEKF_Update`, `AttitudeEKF_PropagateCovariance`, `AttitudeEKF_AccelerometerUpdate`, `AttitudeEKF_MagnetometerUpdate` trong `Core/Src/main.c`; hàm `AttitudeEKF_VectorUpdate` được đánh dấu `unused`, không nên mô tả như đường cập nhật đang chạy.
