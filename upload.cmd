@echo off
setlocal
powershell.exe -NoLogo -NoProfile -ExecutionPolicy Bypass -File "%~dp0scripts\firmware.ps1" -Action Upload %*
exit /b %errorlevel%
