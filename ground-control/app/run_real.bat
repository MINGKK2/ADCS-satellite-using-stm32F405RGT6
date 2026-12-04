@echo off
REM Tram mat dat - giao tiep voi Raspberry Pi qua WiFi bang UDP (giong udp_receiver.py)
if not exist "%~dp0ground\app.py" (
  echo [LOI] Hay dat file .bat nay trong thu muc satellite_real ^(cung cho voi ground, .venv^).
  pause & exit /b 1
)
if not exist "%~dp0.venv\Scripts\python.exe" (
  echo [LOI] Chua co .venv. Chay: python -m venv .venv  roi  .venv\Scripts\python.exe -m pip install -r ground\requirements.txt
  pause & exit /b 1
)
"%~dp0.venv\Scripts\python.exe" "%~dp0ground\ensure_cam_key.py" >nul
if errorlevel 1 (
  pause & exit /b 1
)
set /p "CAM_IMAGE_KEY="<"%USERPROFILE%\.cam_image_key"
if not defined CAM_IMAGE_KEY (
  echo [LOI] Khong doc duoc CAM_IMAGE_KEY tu "%USERPROFILE%\.cam_image_key".
  pause & exit /b 1
)
set SAT_HOST=
set /p "SAT_HOST=IP cua Raspberry Pi (Enter = 192.168.1.199): "
if "%SAT_HOST%"=="" set SAT_HOST=192.168.1.199
echo.
echo Lenh gui toi %SAT_HOST%:5000 ^| Nghe telemetry cong 5001 ^| Giao dien: http://localhost:8000
start "" cmd /c "timeout /t 4 /nobreak >nul & start http://localhost:8000"
cd /d "%~dp0ground"
"%~dp0.venv\Scripts\python.exe" -m uvicorn app:app --host 0.0.0.0 --port 8000
pause
