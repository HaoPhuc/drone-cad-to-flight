@echo off
REM ======================================================================
REM  drone-cad-to-flight - one-time setup (Windows)
REM
REM  HOW TO RUN (Windows terminal: Start, type "cmd", press Enter)
REM
REM    cd C:\path\to\drone-cad-to-flight   (your project folder)
REM
REM    setup.bat                  if you already have MATLAB R2026b
REM    setup.bat -InstallMatlab   if you do NOT have MATLAB yet
REM                               (terminal must be "Run as administrator")
REM
REM  You can also just double-click this file (same as "setup.bat").
REM
REM  WHAT IT DOES
REM    1. installs Python 3.13 with winget, if missing
REM    2. installs Java (Temurin 21) with winget, if missing
REM    3. with -InstallMatlab: installs MATLAB R2026b + Simulink, Simscape,
REM       Simscape Multibody, Simscape Driveline (needs a MathWorks license)
REM    4. starts MATLAB in the background to connect Python and Java and
REM       compile the model; every line should end up [ OK ]
REM
REM  AFTER THAT: open MATLAB, cd to the project folder, type:  fly
REM ======================================================================
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0tools\setup.ps1" %*
pause
