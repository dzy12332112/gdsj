@echo off
setlocal
chcp 65001 >nul
set "PYTHONUTF8=1"
set "src=%~dp0videos"
if not exist "%src%" mkdir "%src%"
if not "%~1"=="" set "src=%~f1"
set "out=%~dp0output"
echo 视频来源 "%src%"
echo 结果目录 "%out%"
"%USERPROFILE%\anaconda3\envs\yolo26\python.exe" "%~dp0label.py" "%src%" "%out%"
if errorlevel 1 (
    echo 处理失败，请检查上方提示。
    pause
    exit /b 1
)
echo 标注完成。
pause
