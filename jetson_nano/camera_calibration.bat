@echo off
chcp 65001 >nul
py -3 -B "%~dp0tools\start_camera_calibration.py" %*
pause
