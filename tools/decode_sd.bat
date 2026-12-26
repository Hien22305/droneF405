@echo off
setlocal
chcp 65001 >nul
cd /d "%~dp0.."

set "PY_CMD=python"
where python >nul 2>nul
if errorlevel 1 (
    if exist "%USERPROFILE%\.platformio\penv\Scripts\python.exe" (
        set "PY_CMD=%USERPROFILE%\.platformio\penv\Scripts\python.exe"
    )
)

echo ========================================================
echo   DroneF405 SD Log Decoder (Auto-detect new flights)
echo ========================================================
"%PY_CMD%" -B tools\decode_sdlog.py %*
echo.
pause
