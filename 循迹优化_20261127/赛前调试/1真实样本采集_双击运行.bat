@echo off
chcp 65001 >nul
cd /d "%~dp0"
echo Collecting real samples for ALL 8 signs (24 each) from COM9...
echo After EACH class: press ENTER to go to next sign (relaxed sign-change).
echo Type m or m10 to shoot MORE images for the CURRENT class; q to quit.
python collect_real_samples.py COM9 24
echo.
pause
