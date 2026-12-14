@echo off
setlocal
cd /d "%~dp0.."
chcp 65001 >nul
set PYTHONUTF8=1
".venv\Scripts\python.exe" -c "import sys" >nul 2>&1
if errorlevel 1 (
    powershell -NoProfile -ExecutionPolicy Bypass -File "%CD%\setup_venv.ps1"
    if errorlevel 1 exit /b 1
)
".venv\Scripts\python.exe" -m apps.launch %*
exit /b %errorlevel%
