# MODE,CHARGING với bốn quang trở

## Sơ đồ chân và phép điều khiển

| Vị trí khi nhìn vào mặt có vách chữ thập | Chân STM32 | Kênh ADC1 |
|---|---|---|
| Trên trái | PC2 | IN12 |
| Trên phải | PC3 | IN13 |
| Dưới trái | PC0 | IN10 |
| Dưới phải | PC1 | IN11 |

STM32 lấy mẫu ADC 12 bit mỗi 50 ms. Sai lệch Roll là `(PC3 + PC1 - PC2 - PC0) / tổng sáng`; sai lệch Pitch là `(PC2 + PC3 - PC0 - PC1) / tổng sáng`. Cả hai mục tiêu góc được cập nhật từ cùng một mẫu; bộ PID tư thế hiện có tạo lệnh motor. Vùng chết là 0,05; bước mục tiêu tối đa 0,12° mỗi 50 ms và giới hạn ±30° từ tư thế lúc vào chế độ. Yaw không dò sáng.

`MODE,CHARGING=1\r\n` tự bật PID Roll/Pitch, tắt PID Yaw và bắt đầu từ tư thế EKF hiện tại. Dữ liệu ADC quá tối, timeout ADC, EKF không hợp lệ hoặc ESTOP sẽ chặn đầu ra motor. `PID=0,0,0` vẫn tắt PID; `MODE,WORKING=1` ngừng cập nhật mục tiêu theo ánh sáng.

## Bước xác nhận trước khi nạp

Theo xác nhận của người lắp mạch, **sáng hơn làm mã ADC giảm**; firmware dùng `SUN_BRIGHTER_HIGH=0` và chuyển giá trị thô thành độ sáng bằng `4095 - ADC`. Mạch tín hiệu tại chân ADC phải nằm trong 0–3,3 V. Trước khi cho motor chạy, kiểm tra việc nghiêng Roll dương đưa phía phải về nguồn sáng, nghiêng Pitch dương đưa phía trên về nguồn sáng; nếu chiều cơ khí ngược, cần đảo chiều cập nhật tương ứng.

Firmware hiện không xuất mẫu ADC quang trở qua CSV telemetry 10 trường; báo cáo này chỉ xác nhận logic bằng build và bài kiểm tra phần mềm, chưa xác nhận hướng motor trên phần cứng.
