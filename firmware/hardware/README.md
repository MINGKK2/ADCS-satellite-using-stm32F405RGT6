# Phần cứng và sơ đồ nối module STM32F405RGT6

Danh mục linh kiện và số lượng dự kiến: [sheet Excel](BOM.xlsx) và [ghi chú BOM](BOM.md).

Hai tờ A3 dưới đây là **hình nối module để báo cáo**, được lưu nguyên bản; chúng **chưa phải schematic/PCB CAD đã kiểm tra ERC, netlist, dòng nguồn và độ an toàn**. Tờ 1 ghi Raspberry Pi trên USART2, trong khi source hiện tại cấu hình **USART1 PA9/PA10 làm đường telemetry/lệnh** và **USART2 PA2/PA3 cho GPS**. Vì vậy **không đấu dây theo hai ảnh mà không đối chiếu lại với board và source**.

- [Tờ 1 — MCU, cảm biến, UART, encoder](wiring/sheet-1-mcu-sensors.png)
- [Tờ 2 — nguồn, INA219, L298N và bánh phản ứng](wiring/sheet-2-power-motors.png)

![Sơ đồ nối module: MCU và cảm biến](wiring/sheet-1-mcu-sensors.png)

![Sơ đồ nối module: nguồn và motor](wiring/sheet-2-power-motors.png)

## Sơ đồ điện chức năng đã đối chiếu từ source

```mermaid
flowchart LR
  SUP[3.3 V logic / GND chung] --> MCU[STM32F405RGT6]
  MCU <-->|PB6 SCL / PB7 SDA| BUS[I²C1 100 kHz]
  BUS --- IMU[IMU MPU6050/MPU6500]
  BUS --- MAG[GY-511 magnetometer]
  BUS --- BAR[BMP280]
  BUS --- TEMP[AHT30]
  BUS --- INA[INA219]
  MCU <-->|PA9 TX / PA10 RX, 115200| TLM[UART telemetry/lệnh]
  MCU <-->|PA2 TX / PA3 RX, 115200| GPS[GPS]
  MCU <-->|USB FS / CDC| USB[PC]
  LIGHT[4 quang trở 0–3.3 V] -->|PC0–PC3 ADC1| MCU
  ENC[3 encoder, một kênh/trục] -->|PA8 / PC6 / PA0| MCU
  MCU -->|PWM + 2 chân chiều/trục| DRV[Driver motor]
  DRV --> RW[3 bánh phản ứng]
```

Sơ đồ trên thể hiện **quan hệ tín hiệu**, không xác nhận một thiết kế nguồn/PCB cụ thể. Điện áp analog ở PC0–PC3 phải nằm trong dải GPIO 3,3 V; motor có nguồn công suất riêng theo driver thực tế, còn GND tín hiệu cần được đối chiếu trên mạch. Không cấp 12 V vào chân MCU.

## Bảng chân firmware hiện tại

| Chức năng | Chân STM32 | Nguồn trong mã |
| --- | --- | --- |
| I²C1 SCL / SDA | PB6 / PB7 | `Core/Src/main.c` I²C recovery, `STM32CubeIDE.ioc` |
| Telemetry và lệnh USART1 | PA9 TX / PA10 RX | `Core/Src/usart.c`, 115200 8N1 |
| GPS USART2 | PA2 TX / PA3 RX | `Core/Src/usart.c`, 115200 8N1 |
| USB CDC | PA11 / PA12 | `STM32CubeIDE.ioc`, `USB_DEVICE/` |
| Bốn quang trở | PC0, PC1, PC2, PC3 | `Core/Src/main.c`, ADC1 IN10–IN13 |
| PWM Roll / Pitch / Yaw | PA6 / PA7 / PB0 | `Core/Src/main.c` startup motor |
| Chiều Roll | PC4 / PC5 | `Core/Src/main.c` startup motor |
| Chiều Pitch | PB12 / PB13 | `Core/Src/main.c` startup motor |
| Chiều Yaw | PB1 / PB8 | `Core/Src/main.c` startup motor |
| Encoder Roll / Pitch / Yaw | PA8 / PC6 / PA0 | `Core/Src/main.c` startup encoder |

### Vị trí quang trở

Nhìn vào mặt vách chữ thập: **trên trái PC2**, **trên phải PC3**, **dưới trái PC0**, **dưới phải PC1**. Source dùng `SUN_BRIGHTER_HIGH=0`, tức sáng hơn làm giá trị ADC thấp hơn. Xem [logic CHARGING](../SUN-TRACKER-CHARGING.md). Đây là quy ước lắp đặt đã khai báo trong mã/tài liệu, cần xác nhận lại chiều motor trên cấu hình cơ khí thực tế.

## Hồ sơ điện còn thiếu trước khi gọi là sơ đồ chế tạo

Chưa có trong repository: schematic nguồn gốc có thể chỉnh sửa (KiCad/EasyEDA), netlist/ERC, PCB layout/Gerber, BOM chốt linh kiện, mặt cắt dây/đầu nối, kiểm tra dòng khởi động motor và bản đo điện áp trên board. Nhóm phần cứng cần đưa những tệp này vào `hardware/` sau khi xác minh. Hai PNG trên không thay thế các tệp đó.
