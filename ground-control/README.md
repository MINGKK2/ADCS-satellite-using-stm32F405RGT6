# Ground Control — khu vực chờ source

Thư mục này dành cho nhóm phụ trách Ground Control (GC). **Chưa đưa source GC vào đợt công bố STM32 này.** Viewer thử nghiệm cũ đã được dọn khỏi cây tệp hiện tại để người phụ trách nhập đúng bản GC cần bàn giao.

Khi nhận source, người phụ trách bổ sung:

1. Mã nguồn, dependency/lockfile, cách chạy và build trên máy mới; không commit `.venv`, `node_modules`, file sinh ra hoặc khóa bí mật.
2. Sơ đồ kiến trúc GC, màn hình và luồng lệnh/telemetry, cấu hình mạng/cổng, hướng dẫn demo và khắc phục lỗi kết nối.
3. Đặc tả giao thức thực tế ở từng đoạn GC ↔ Pi/cFS ↔ STM32, bao gồm framing, mã hóa, quản lý khóa, lệnh ảnh và kiểm thử tương thích. Cấu trúc UART trực tiếp của STM32 hiện được ghi trong [`firmware/PROTOCOL.md`](../firmware/PROTOCOL.md); không suy ra UDP/cFS từ CSV đó.
4. Ảnh chụp giao diện, bản quyền asset, kết quả test, phiên bản tương ứng và người bảo trì.

Đề xuất đặt ứng dụng trong `ground-control/src/` và tài liệu trong `ground-control/docs/`, hoặc giữ layout gốc của ứng dụng nếu đã có hệ build; cập nhật README này khi bàn giao.
