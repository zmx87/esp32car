@echo off
title 4CH Track Live Read - via ST-Link
echo ============================================
echo   4CH Track Sensor Live Reader (ST-Link RAM)
echo.
echo   STM32 firmware writes sensor byte to RAM 0x20004F00
echo   This tool reads it via ST-Link, no USB-TTL needed.
echo.
echo   Hold WHITE paper under each of the 4 probes one by one,
echo   watch which bit flips. Report which bit changes per probe.
echo.
echo   Press Ctrl+C to quit.
echo ============================================
echo.
set "PY=C:\Users\test\.workbuddy\binaries\python\versions\3.13.12\python.exe"
if not exist "%PY%" set "PY=python"
"%PY%" "%~dp0track_read_live.py" %*
echo.
pause
