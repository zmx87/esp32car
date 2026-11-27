@echo off
title ESP32-CAM Frame Monitor COM9 115200
echo ============================================
echo   ESP32-CAM Frame Monitor
echo   Port: COM9   Baud: 115200
echo   Close any serial tool using COM9 first.
echo   Type command then Enter: v=live view  p=status  x=classify  l=templates  1..8=save template  c=clear
echo   Press Ctrl+C to quit.
echo ============================================
echo.
python "%~dp0esp32_frame_monitor.py" COM9 115200
echo.
pause
