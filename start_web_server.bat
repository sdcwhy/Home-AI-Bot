@echo off
rem ============================================
rem  HOME_AI_BOT mobile web server
rem  Phone: http://192.168.1.2:8765
rem  Usage: start_web_server.bat [COMxx]  (default COM30)
rem         start_web_server.bat list      (list COM ports)
rem ============================================
setlocal
cd /d "%~dp0"
if "%~1"=="" (
  set COM=COM30
) else if /i "%~1"=="list" (
  python -c "import serial.tools.list_ports as l; [print('  ', p.device, '-', p.description[:50]) for p in l.comports()]"
  exit /b 0
) else (
  set COM=%~1
)
echo.
echo === HOME_AI_BOT web server: serial=%COM%  phone=http://192.168.1.2:8765 ===
echo (close this window before flashing with arduino-cli -p %COM%)
python -u server\homeai_server.py --port %COM% --http-port 8765
echo.
echo Server stopped.
pause
