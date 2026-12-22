@echo off
chcp 65001 >nul
echo GF3 Lab - installing. This takes a while the first time (downloads several hundred MB).
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0lab\install_windows.ps1"
if errorlevel 1 (
  echo.
  echo Install FAILED. Read the red message above, fix it, and run this file again.
)
echo.
pause
