@echo off
rem ============================================
rem  HOME_AI_BOT HAOS/MQTT bridge
rem  HAOS broker: 192.168.1.14:1883
rem  Usage: start_mqtt_bridge.bat [COMxx]  (default COM30)
rem         start_mqtt_bridge.bat list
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
echo === HOME_AI_BOT MQTT bridge: serial=%COM%  broker=192.168.1.14:1883 ===
python -u HAOS\mqtt_bridge.py --port %COM% --baud 115200
echo.
echo Bridge stopped.
pause
