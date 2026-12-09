@echo off
title Mercedes M60/1 eBooster Cockpit (http://127.0.0.1:8060)
cd /d "%~dp0"
REM Optionally set PY to your venv's python.exe; otherwise system python is used.
set PY=python

echo.
echo ===============================================================
echo   Mercedes M256 M60/1 eBooster Cockpit - TEENSY HARDWARE MODE
echo   URL: http://127.0.0.1:8060
echo   Close the Arduino Serial Monitor first (one app per COM port).
echo   Spacebar = Instant E-Stop (0x0000). Wait for 0 RPM before
echo   opening the 48V contactor!
echo ===============================================================
echo.

%PY% m60_cockpit.py --serial auto --port 8060
pause
