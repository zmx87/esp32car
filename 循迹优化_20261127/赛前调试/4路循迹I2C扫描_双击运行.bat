@echo off
title 4CH Track I2C Scanner - STM32 PA9/PA10
echo ============================================
echo   4CH Track I2C Scan Diagnostic
echo   Auto-detect COM port, baud 115200
echo.
echo   USB-TTL wiring:
echo     TXD -^ STM32 PA10
echo     RXD -^ STM32 PA9
echo     GND -^ STM32 GND
echo     VCC: DO NOT CONNECT
echo.
echo   Firmware rescans every 3s. Write down FOUND addr line.
echo   Press Ctrl+C to quit.
echo ============================================
echo.
python "%~dp0i2c_scan_monitor.py" %*
echo.
pause
