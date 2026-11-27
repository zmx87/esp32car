@echo off
title 4CH Track Multi-Method I2C Probe
echo ============================================
echo   4CH Track Multi-Method I2C Probe (ST-Link)
echo.
echo   Halt STM32, read sensor via 5 I2C methods.
echo   Hold BLACK paper under each of 4 probes,
echo   watch which column changes (marked with !).
echo.
echo   Runs 25 seconds then exits automatically.
echo ============================================
echo.
set "PY=C:\Users\test\.workbuddy\binaries\python\versions\3.13.12\python.exe"
if not exist "%PY%" set "PY=python"
"%PY%" "%~dp0probe_live_methods.py" %*
echo.
pause
