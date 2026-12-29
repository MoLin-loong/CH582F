@echo off
setlocal
title AI Reface - CH582F Bluetooth OTA + USB Debug
call "%~dp0ota.cmd" --usb-debug
set "result=%errorlevel%"
pause
exit /b %result%
