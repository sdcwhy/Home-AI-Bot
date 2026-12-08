@echo off
rem ============================================
rem  Start both: mobile web server + MQTT bridge
rem  Usage: start_all.bat [COMxx]  (default COM30)
rem  NOTE: one COM port = one process. The second
rem  window keeps retrying until the first closes.
rem ============================================
setlocal
cd /d "%~dp0"
if "%~1"=="" (
  set COM=COM30
) else (
  set COM=%~1
)
start "HOMEAI-WebServer" cmd /k "%~dp0start_web_server.bat" %COM%
start "HOMEAI-MQTT" cmd /k "%~dp0start_mqtt_bridge.bat" %COM%
echo.
echo Launched 2 windows (serial=%COM%):
echo   HOMEAI-WebServer  -^> phone http://192.168.1.2:8765
echo   HOMEAI-MQTT       -^> HAOS 192.168.1.14:1883
echo NOTE: close one window to let the other take the serial.
