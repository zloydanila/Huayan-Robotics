@echo off
setlocal
chcp 65001 >nul
set "PYTHONUTF8=1"
cd /d "%~dp0"
set "PYTHONPATH=%CD%"
".venv\Scripts\python.exe" -m experiments.ferret.milling_check
if errorlevel 1 (
  pause
  exit /b 1
)
