@echo off
rem Restarts the USB hub of the ST-Link when it is no longer detected (LED blinking), without restarting
rem Windows. Accept the Windows administrator prompt (UAC). The hub is USB_HUB in start-web.local.bat.
if exist "%~dp0start-web.local.bat" call "%~dp0start-web.local.bat"
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0tools\usb-reset.ps1"
pause
