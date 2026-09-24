@echo off
REM Double-click to record 1 minute of mai RAW_34 touch data to a CSV next to this file.
REM To change the duration, run from a terminal:  record_raw34.bat -Seconds 90
setlocal
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0record_raw34.ps1" %*
echo.
pause
