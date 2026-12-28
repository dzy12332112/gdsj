@echo off
"%USERPROFILE%\anaconda3\envs\yolo26\python.exe" "%~dp0camera_detect.py" %*
if errorlevel 1 pause
