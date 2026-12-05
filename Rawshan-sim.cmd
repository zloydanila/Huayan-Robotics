@echo off
rem Rawshan SIMULATION: the station without the robot and camera (rawshan/station/sim, docs/simulation.md).
rem   Rawshan-sim.cmd          -- a plaster wall
rem   Rawshan-sim.cmd box      -- a part on the table (also: hood, step)
rem Data and calibrations of the simulation are kept apart, in data\sim\. Do not run it next to the real server
rem (the same port 8000).
chcp 65001 >nul
cd /d "%~dp0"
title Rawshan SIMULATION
set SCENE=%1
if "%SCENE%"=="" set SCENE=wall

if not exist ".venv\Scripts\python.exe" (
    echo [!] .venv\Scripts\python.exe not found - the repo is incomplete or the venv is broken.
    pause
    exit /b 1
)
".venv\Scripts\python.exe" -c "import sys" >nul 2>&1
if errorlevel 1 (
    echo Setting up .venv for this computer...
    powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0setup_venv.ps1"
    if errorlevel 1 (
        pause
        exit /b 1
    )
)

echo Rawshan SIMULATION, scene %SCENE% - the browser opens in a few seconds.
start "" /min powershell -NoProfile -WindowStyle Hidden -Command "for ($i = 0; $i -lt 60; $i++) { try { Invoke-WebRequest -UseBasicParsing http://localhost:8000/rawshan/api/state -TimeoutSec 1 | Out-Null; Start-Process 'http://localhost:8000/ui/'; break } catch { Start-Sleep -Milliseconds 500 } }"
".venv\Scripts\python.exe" apps\web\server.py --sim %SCENE%
echo.
echo Server stopped.
pause
