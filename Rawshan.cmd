@echo off
rem Rawshan: one-click start. Starts the web server and opens the page.
rem If the server is already running, only opens the page.
chcp 65001 >nul
cd /d "%~dp0"
title Rawshan server

powershell -NoProfile -Command "try { Invoke-WebRequest -UseBasicParsing http://localhost:8000/rawshan/api/state -TimeoutSec 2 | Out-Null; exit 0 } catch { exit 1 }"
if %errorlevel%==0 (
    echo Rawshan already running - opening the page.
    start "" "http://localhost:8000/ui/"
    exit /b 0
)

if not exist ".venv\Scripts\python.exe" (
    echo [!] .venv\Scripts\python.exe not found - the repo is incomplete or the venv is broken.
    pause
    exit /b 1
)

rem pyvenv.cfg is per computer (not in git): write it if .venv can't start here.
".venv\Scripts\python.exe" -c "import sys" >nul 2>&1
if errorlevel 1 (
    echo Setting up .venv for this computer...
    powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0setup_venv.ps1"
    if errorlevel 1 (
        pause
        exit /b 1
    )
)

echo Starting Rawshan... the browser opens in a few seconds.
echo Keep this window open while working. To stop the server: close it or press Ctrl+C.
echo.
start "" /min powershell -NoProfile -WindowStyle Hidden -Command "for ($i = 0; $i -lt 60; $i++) { try { Invoke-WebRequest -UseBasicParsing http://localhost:8000/rawshan/api/state -TimeoutSec 1 | Out-Null; Start-Process 'http://localhost:8000/ui/'; break } catch { Start-Sleep -Milliseconds 500 } }"
".venv\Scripts\python.exe" robot\web\server.py
echo.
echo Server stopped.
pause
