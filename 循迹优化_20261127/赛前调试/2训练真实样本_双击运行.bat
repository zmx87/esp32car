@echo off
chcp 65001 >nul
cd /d "%~dp0"
echo Training with real samples from .\real_samples (ALL 8 signs) ...
echo Old library will be backed up as sign_templates_synth_backup.h
python train_real.py
echo.
pause
