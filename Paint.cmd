@echo off
call "%~dp0apps\launch.cmd" paint %*
if errorlevel 1 pause
