# Raspberry Pi 3B — source cFS

Thư mục [`CFS/`](CFS/README.md) chứa snapshot source cFS do nhóm cung cấp, gồm cFE, OSAL, PSP, các app và cấu hình mission. Bản sao này lấy từ **working tree**, có chỉnh sửa cục bộ so với upstream NASA; các submodule được chép thành thư mục source thường. Xem [ghi chú nhập source](CFS-IMPORT.md). Chưa đưa service systemd, dữ liệu chạy thực tế hoặc file khóa mã hóa của Pi vào đây.

Người phụ trách Pi tiếp tục bổ sung và xác minh:

1. Danh sách gói, kiến trúc tiến trình/cFS app, lệnh build/run đã kiểm tra trên Pi 3B, phiên bản Raspberry Pi OS và cấu hình phần cứng UART/USB thực tế.
2. File systemd mẫu, biến môi trường mẫu, đường dẫn thiết bị, cách cài đặt, chạy/dừng, xem log và khôi phục sau reboot. Dùng placeholder cho IP/host; không hard-code địa chỉ của một mạng cá nhân làm mặc định bắt buộc.
3. Đặc tả đường GC ↔ Pi: UDP port, frame, xác thực/mã hóa, quản lý nonce/khóa, lệnh camera và phản hồi lỗi. Chỉ mô tả những cơ chế có trong source bàn giao.
4. Đặc tả đường Pi ↔ STM32, ánh xạ lệnh và telemetry, phép thử xuyên suốt cùng phiên bản firmware tương thích theo [`firmware/PROTOCOL.md`](../firmware/PROTOCOL.md).
5. Sơ đồ khối, sơ đồ nối GPIO UART/nguồn/GND, ảnh lắp đặt, log kiểm thử và giấy phép thành phần.

Source cFS nằm ở `raspberry-pi-3b/CFS/` đúng cấu trúc thư mục đầu vào; đừng chạy lệnh build từ README upstream mà chưa kiểm tra các thay đổi mission và cấu hình Pi của nhóm.

## Script truyền ảnh từ Pi

[`scripts/image_tx.py`](scripts/image_tx.py) và [`scripts/image_watch.py`](scripts/image_watch.py) được chép nguyên bản từ `/home/adcs1/` trên Pi 3B. Pi không có tệp tên `watch.py`; script theo dõi thực tế là `image_watch.py`. Script theo dõi đợi thư mục gói ảnh mới trong `/home/adcs1/camera_packets`, rồi gọi `image_tx.py` để gửi ảnh qua UDP tới Ground Control. `image_tx.py` dùng AES-GCM và yêu cầu biến môi trường `CAM_IMAGE_KEY` gồm 64 ký tự hex; khóa không nằm trong repository.

Bản chép giữ nguyên đường dẫn `/home/adcs1/`, IP Ground Control `192.168.152.63` và cổng ảnh `5003` đang hard-code trong `image_watch.py`. Cần đối chiếu chúng với môi trường triển khai trước khi chạy ở Pi khác. Chưa kiểm thử truyền ảnh từ bản chép trong repository.
