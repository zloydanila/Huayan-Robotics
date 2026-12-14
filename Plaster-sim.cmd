@echo off
call "%~dp0apps\launch.cmd" plaster-sim %*
if errorlevel 1 pause
