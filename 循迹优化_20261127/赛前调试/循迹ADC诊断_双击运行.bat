@echo off
title 循迹 ADC 诊断 - STM32 PA9/PA10
echo ============================================
echo   循迹 ADC 诊断（读 STM32 板，不是 ESP32-CAM）
echo   自动找 COM 口，波特率 115200
echo.
echo   接线：USB-TTL 的 TXD -^ STM32 PA10
echo         USB-TTL 的 RXD -^ STM32 PA9
echo         USB-TTL 的 GND -^ STM32 GND
echo         VCC 不要接！
echo.
echo   用白纸挡住左/中/右探头，看 L/M/R 哪一路跳变
echo   Ctrl+C 退出
echo ============================================
echo.
python "%~dp0track_adc_monitor.py" %*
echo.
pause
