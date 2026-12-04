# Build và nạp STM32F405RGT6

Áp dụng cho dự án STM32CubeIDE trong [`firmware/`](README.md). Thao tác nạp cần board thật và người vận hành xác nhận đúng cổng/thiết bị; tài liệu này không nói rằng source worktree hiện tại đã được nạp hoặc kiểm tra trên board.

## Chuẩn bị và build

1. Cài STM32CubeIDE có toolchain GNU ARM cho STM32. Trong **File → Import → Existing Projects into Workspace**, chọn thư mục `firmware/` chứa `.project` và `.cproject`, rồi import project `STM32CubeIDE`.
2. Kiểm tra cấu hình **Debug hoặc Release** đang dùng linker [`STM32F405RGTX_FLASH_CAL.ld`](STM32F405RGTX_FLASH_CAL.ld), không thay bằng linker mặc định. Script này dành sector Flash 11 `0x080E0000–0x080FFFFF` (128 KiB) cho nhật ký hiệu chuẩn; vùng ứng dụng chỉ đến trước `0x080E0000`.
3. Chọn **Project → Build Project**. Kiểm tra lỗi/warning của compiler/linker và artifact `Debug/STM32CubeIDE.elf` hoặc `Release/STM32CubeIDE.elf`. Không lấy BIN/HEX cũ nếu build mới thất bại.
4. Với cấu hình Debug đã sinh `Debug/makefile`, có thể rebuild cưỡng bức và xuất BIN/HEX bằng script ở gốc repo:

```powershell
powershell -ExecutionPolicy Bypass -File .\tools\build-stable.ps1
python .\tools\check-calibration-elf.py .\firmware\Debug\STM32CubeIDE.elf
Get-FileHash .\firmware\Debug\STM32CubeIDE.bin -Algorithm SHA256
```

[`tools/build-stable.ps1`](../tools/build-stable.ps1) đang có đường dẫn mặc định đến CubeIDE 2.1.1 trên **máy của tác giả**. Trên máy khác, truyền `-ToolchainBin` và `-MakeExe` trỏ đúng thư mục GCC/bin và `make.exe`, hoặc build trực tiếp trong CubeIDE. [`tools/check-calibration-elf.py`](../tools/check-calibration-elf.py) kiểm tra load segment của ELF không chồng lên sector hiệu chuẩn; đây là kiểm tra tĩnh, chưa chứng minh sector sẽ được giữ khi thao tác nạp chọn sai kiểu erase. Định dạng telemetry dùng số nguyên fixed point trong [`Core/Src/telemetry_protocol.c`](Core/Src/telemetry_protocol.c), không cần bật `_printf_float` để in CSV.

**Lưu ý CubeMX:** `.ioc` không chứa hết những cấu hình GPIO/timer/UART/ADC được viết trực tiếp trong source. Trước khi dùng **Generate Code**, sao lưu nhánh và so diff toàn bộ `Core/`, `USB_DEVICE/`, `.cproject` và linker script; việc tái sinh có thể thay đổi cấu hình đang chạy.

## Nạp qua USB DFU

1. Tháo/ngắt nguồn công suất motor và bảo đảm các bánh phản ứng không thể quay ngoài ý muốn. Dùng USB dữ liệu của board STM32 và đưa board vào **System Memory DFU** theo jumper/nút BOOT0, RESET của **đúng board đang dùng**; kiểm tra STM32CubeProgrammer nhận diện đúng STM32F405. Quy trình nút cụ thể phụ thuộc phiên bản board, vì repo chưa có bản vẽ board xác nhận.
2. Nếu board đã có dữ liệu hiệu chuẩn, **đọc và sao lưu sector 11 `0x080E0000–0x080FFFFF`** bằng CubeProgrammer trước khi ghi. Giữ bản dump ở nơi riêng tư ngoài Git và lưu SHA-256 để đối chiếu. Xác nhận địa chỉ và chiều dài 128 KiB trước khi đọc.
3. Chọn ELF/HEX **vừa build** trong CubeProgrammer, kiểm tra vùng sẽ ghi chỉ thuộc application Flash, thực hiện erase theo các sector ứng dụng cần thiết. **Không chọn Full chip erase/Mass erase**, vì thao tác đó xóa luôn hiệu chuẩn. Dùng chức năng verify/read-back của programmer để kiểm tra image.
4. Đọc lại sector 11, so checksum với bản sao lưu. Nếu khác, dừng và điều tra trước khi chạy điều khiển. Thoát DFU về boot ứng dụng (BOOT0 ở trạng thái chạy Flash theo board), reset.
5. Với motor còn ngắt nguồn công suất, kiểm tra USB CDC hoặc USART1 115200 8N1 xuất đúng 10 trường CSV/CRLF theo [`PROTOCOL.md`](PROTOCOL.md). Sau đó mới kiểm tra cảm biến, chiều motor, ESTOP và điều khiển với phương án giữ an toàn cơ khí.

Ghi vào biên bản/release: commit, cấu hình Debug/Release, SHA-256 ELF/BIN, phiên bản CubeIDE/CubeProgrammer, board, trạng thái nguồn, sector đã xóa, kết quả verify, checksum sector hiệu chuẩn trước/sau, vài dòng telemetry và kết quả thử lệnh. Không commit dump Flash chứa hiệu chuẩn của một board cụ thể. Lịch sử nạp DFU của các bản cũ có trong [`docs/README-V9.md`](../docs/README-V9.md); kết quả đó **không xác nhận** bản source hiện tại.
