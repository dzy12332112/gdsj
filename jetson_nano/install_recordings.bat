@echo off
chcp 65001 >nul
py -3 -B "%~dp0tools\camera_files.py" --install %*
pause
