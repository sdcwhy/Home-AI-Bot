@echo off
rem ============================================
rem  Allow phone access: Windows Firewall rule
rem  for port 8765 TCP inbound. Run ONCE as
rem  administrator (right-click - Run as admin).
rem ============================================
net session >nul 2>&1
if %errorlevel% neq 0 (
  echo Need admin. Re-launching elevated...
  powershell -Command "Start-Process -FilePath '%~f0' -Verb RunAs"
  exit /b
)
netsh advfirewall firewall delete rule name="HOME_AI_BOT Web 8765" >nul 2>&1
netsh advfirewall firewall add rule name="HOME_AI_BOT Web 8765" dir=in action=allow protocol=TCP localport=8765
echo.
echo Firewall rule added: TCP 8765 inbound allowed.
echo Phone can now open http://192.168.1.2:8765
pause
