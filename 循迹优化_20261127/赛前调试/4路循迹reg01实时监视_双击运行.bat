@echo off
chcp 65001 >nul
cd /d "D:\car\赛前调试"
"C:\Users\test\.workbuddy\binaries\python\versions\3.13.12\python.exe" track_reg_live.py
echo.
echo === done, press any key to close ===
pause >nul
