@echo off
title Mercedes M60/1 eBooster Cockpit - SIMULATOR (http://127.0.0.1:8060)
cd /d "%~dp0"
REM Optionally set PY to your venv's python.exe; otherwise system python is used.
set PY=python

%PY% m60_cockpit.py --sim --port 8060
pause
