@echo off
setlocal
powershell.exe -NoLogo -NoProfile -ExecutionPolicy Bypass -File "%~dp0scripts\firmware.ps1" -Action CleanBuild %*
exit /b %errorlevel%
