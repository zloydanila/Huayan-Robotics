@echo off
call "%~dp0apps\launch.cmd" paint-sim %*
if errorlevel 1 pause
