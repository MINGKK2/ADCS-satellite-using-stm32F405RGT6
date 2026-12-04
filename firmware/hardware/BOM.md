# Sheet linh kiện cho phần STM32 ADCS

[Tải bảng linh kiện Excel](BOM.xlsx). Bảng gồm **18 dòng linh kiện/nhóm lắp** với số lượng dự kiến, vai trò, căn cứ và trạng thái xác minh. Đây là danh mục để nhóm rà soát lắp đặt và mua sắm; **chưa phải BOM chế tạo đã chốt mã hàng**.

## Phạm vi

- **Được mã hỗ trợ:** STM32F405RGT6; IMU MPU6050/MPU6500; từ kế GY-511; BMP280; AHT30; INA219; bốn quang trở PC0–PC3; GPS qua USART2; ba encoder; ba kênh điều khiển motor và ba bánh phản ứng.
- **Chỉ thấy trong hai hình nối module:** hai module L298N, bộ hạ áp LM2596, pin 3S, hai điện trở kéo lên I²C 4,7 kΩ, ba tụ 100 nF trên motor và dây/đầu nối. Cần kiểm tra lại trên phần cứng thực tế; hình chưa phải schematic CAD đã thẩm định.
- **Chưa có thông số mua hàng:** mã nhà sản xuất, công suất/dòng cho motor và driver, loại pin, dung sai linh kiện, kích thước bánh đà, đầu nối, nhà cung cấp, đơn giá. Những ô này được để trạng thái cần xác nhận thay vì điền giả định.

USART1 PA9/PA10 là đường telemetry/lệnh theo source hiện tại. Nhãn Raspberry Pi ↔ USART2 trên hình cũ **không đúng với firmware hiện tại**; USART2 PA2/PA3 dùng cho GPS. Xem [bảng chân và giới hạn của sơ đồ](README.md).
