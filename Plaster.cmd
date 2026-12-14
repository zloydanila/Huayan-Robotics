@echo off
call "%~dp0apps\launch.cmd" plaster %*
if errorlevel 1 pause
