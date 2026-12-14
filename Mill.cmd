@echo off
call "%~dp0apps\launch.cmd" mill %*
if errorlevel 1 pause
