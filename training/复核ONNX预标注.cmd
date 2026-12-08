@echo off
setlocal
cd /d "%~dp0.."
set "PYTHONUTF8=1"
set "ROBOT_PY=E:\scrcpy\scrcpy-win64-v5.0.1\.venv\Scripts\python.exe"
if not exist "%ROBOT_PY%" set "ROBOT_PY=python"
set "TARGET=windows\test_data\red_train_20261110\frames"
set "LABELS=%TARGET%\labels.onnx-review.json"
if not exist "%LABELS%" (
    echo Review file not found: %LABELS%
    pause
    exit /b 1
)
"%ROBOT_PY%" windows\label_boxes.py "%TARGET%" --labels "%LABELS%"
set "CODE=%ERRORLEVEL%"
if not "%CODE%"=="0" pause
exit /b %CODE%
