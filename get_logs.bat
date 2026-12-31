@echo off
rem Double-click (or run  get_logs.bat  in the Android Studio Terminal): robot logs -> Downloads\ROBOT_LOGS
powershell -ExecutionPolicy Bypass -File "%~dp0tools\get_logs.ps1"
pause
