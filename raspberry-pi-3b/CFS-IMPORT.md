# Ghi chú nhập source cFS

Ngày nhập: 04/12/2026. Nguồn là thư mục cFS do nhóm cung cấp; phần gốc báo commit `5a9b075` của cFS bundle, **nhưng working tree và một số submodule có chỉnh sửa cục bộ**, nên commit đó không mô tả đầy đủ snapshot này.

Đã chép source, cấu hình, tài liệu và giấy phép vào [`CFS/`](CFS/README.md). Không chép metadata Git lồng (`.git`), thư mục `build-native_std/`, log build, file `.pyc` và `__pycache__`. Các thư mục từng là submodule nằm trong snapshot như source thường. Bản gốc trong Downloads không bị sửa.

Trong source có `apps/cam_app`, `apps/uart_app`, `apps/wifi_ci_app`, `apps/wifi_to_app`, `apps/mission_interface` cùng cFE/OSAL/PSP và các app cFS khác. Việc có thư mục source **không chứng minh app đang được nạp trong runtime trên Pi**; cần kiểm tra cấu hình target và bản build thực tế.

Ứng dụng `apps/wifi_to_app/fsw/src/wifi_to_app.c` chứa IP đích `192.168.152.38` và đọc khóa AES từ `/home/adcs1/.cam_image_key`. Không có file khóa trong snapshot. IP này cần đối chiếu với mạng demo trước khi build/chạy; không xem nó là địa chỉ Ground Control được xác nhận. Bản nhập này chưa được build, chạy hoặc kiểm tra giao tiếp với STM32/GC trên Pi 3B.

Giấy phép và tài liệu upstream được giữ nguyên trong `CFS/`, gồm [`CFS/LICENSE`](CFS/LICENSE). Khi cập nhật từ NASA upstream, so sánh cả các sửa đổi mission trước khi thay thế source.
