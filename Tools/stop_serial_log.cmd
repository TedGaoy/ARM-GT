@echo off
chcp 65001 >nul
powershell.exe -NoLogo -NoProfile -ExecutionPolicy Bypass -File "%~dp0serial_logger.ps1" -Port COM7 -Stop
pause
