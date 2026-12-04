# Ground Control

Mã ứng dụng Ground Control nằm trong [`app/`](app/README.md). Source được lấy từ file `satellite_real (2) (1).zip` do nhóm cung cấp ngày 04/12/2026. Đây là bản source trong ZIP, chưa xác nhận tương thích với bản cFS đang chạy trên Pi hoặc firmware STM32 hiện tại.

Thư mục `app/ground/` chứa FastAPI, trang HTML/CSS/JavaScript, bộ nhận ảnh UDP và các dependency. `app/run_real.bat` chạy với Pi thật, `app/run_sim.bat` chạy cùng `app/tools/udp_pi_sim.py` để mô phỏng. File ZIP còn có `.venv`, ảnh nhận, log telemetry và một gateway vệ tinh cũ; các thành phần đó không được nhập vào Ground Control.

Để chạy trên Windows, tạo môi trường ảo trong `app/`, cài `app/ground/requirements.txt`, rồi dùng một trong hai file `.bat`. Xem [hướng dẫn ứng dụng](app/README.md) về cổng mạng, khóa ảnh và các giới hạn của bản bàn giao.
