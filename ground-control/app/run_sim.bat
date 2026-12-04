@echo off
setlocal
chcp 65001 >nul
REM Chay thu khong can Pi: Pi gia lap (UDP) + tram mat dat tren cung 1 may
if not exist "%~dp0ground\app.py" (
  echo [LOI] Hay dat file .bat nay trong thu muc satellite_real ^(cung cho voi ground, .venv^).
  pause
  exit /b 1
)
if not exist "%~dp0.venv\Scripts\python.exe" (
  echo [LOI] Chua co .venv. Chay: python -m venv .venv  roi  .venv\Scripts\python.exe -m pip install -r ground\requirements.txt
  pause
  exit /b 1
)
if not exist "%~dp0tools\udp_pi_sim.py" (
  echo [LOI] Khong tim thay tools\udp_pi_sim.py
  pause
  exit /b 1
)

set "SAT_HOST=127.0.0.1"
set "GCS_HOST=127.0.0.1"
set "SIM_MODE=1"

cd /d "%~dp0"
start "Pi gia lap (UDP)" cmd /k ""%~dp0.venv\Scripts\python.exe" "%~dp0tools\udp_pi_sim.py" --gcs 127.0.0.1"
start "Tram mat dat" cmd /k ""%~dp0.venv\Scripts\python.exe" -m uvicorn app:app --app-dir "%~dp0ground" --host 127.0.0.1 --port 8000"

timeout /t 5 /nobreak >nul
start "" http://localhost:8000
