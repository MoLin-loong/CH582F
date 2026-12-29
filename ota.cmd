@echo off
setlocal
pushd "%~dp0" || exit /b 1
if /i "%~1"=="--scan-only" goto run
if /i "%~1"=="--probe" goto run
if /i "%~1"=="--usb-debug" goto usb_debug
call build.cmd -OTA
if errorlevel 1 goto failed
if "%~1"=="" (
    python -u tools\ota_flash.py --first
) else (
    python tools\ota_flash.py %*
)
goto finish

:usb_debug
call build.cmd -OTA -UsbDebug
if errorlevel 1 goto failed
echo Wake the board now. Disconnect the phone before upgrading the first AI Reface found.
python -u tools\ota_flash.py --first

:finish
if errorlevel 1 goto failed
popd
if "%~1"=="" pause
exit /b 0

:failed
popd
if "%~1"=="" pause
exit /b 1
