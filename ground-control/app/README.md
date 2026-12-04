# Ứng dụng Ground Control

Ứng dụng dùng FastAPI tại `ground/app.py` để phục vụ giao diện web (`http://localhost:8000`), nhận telemetry UDP và chuyển lệnh từ giao diện tới Pi. Cấu trúc `ground/`, `tools/` và hai file `.bat` được giữ từ ZIP để các đường dẫn chạy vẫn có hiệu lực.

## Chuẩn bị trên Windows

Mở PowerShell tại thư mục này:

```powershell
py -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r ground\requirements.txt
```

Chạy `run_real.bat` khi kết nối Pi; file batch sẽ hỏi IP của Pi. Chạy `run_sim.bat` để mở trình mô phỏng UDP và giao diện trên cùng máy. Hai chương trình đều cần cổng web 8000; không chạy đồng thời.

## Giao tiếp trong source này

- Lệnh gửi tới IP Pi ở UDP 5000 (`SAT_HOST`, `CMD_PORT`). `ground/app.py` có cả gói nhị phân điều khiển góc và một số lệnh ASCII. Đường lệnh qua Pi/cFS cần được kiểm thử cùng bản Pi thực tế.
- Telemetry nhận tại UDP 5001 (`TLM_PORT`), gồm 10 trường CSV. Code còn xử lý gói telemetry AES-GCM khi không ở chế độ mô phỏng; khóa lấy từ `CAM_IMAGE_KEY`.
- Ảnh nhận tại UDP 5003 qua `ground/image_rx.py`, mã hóa AES-GCM. Cổng 5002 được mở cho ACK lệnh chụp ảnh.

`run_real.bat` tạo hoặc đọc khóa tại `%USERPROFILE%\.cam_image_key` và đưa vào biến môi trường. Pi phải dùng cùng khóa để giao tiếp mã hóa; không đưa file khóa vào Git. IP mặc định `192.168.1.199` trong file batch là giá trị của bản ZIP, nên nhập IP Pi thực tế khi chạy. Chương trình tạo `ground/logs/` và `ground/captures/` lúc chạy; hai thư mục này được bỏ qua bởi Git.

Chưa cài dependency hoặc thử giao tiếp thực tế từ bản source mới nhập trong repository.
