@echo off
REM Runs all flight checks in MATLAB R2026b without the GUI.
REM Results: logs\flighttest.txt
cd /d "%~dp0"
"C:\Program Files\MATLAB\R2026b\bin\matlab.exe" -batch "flighttest"
pause
