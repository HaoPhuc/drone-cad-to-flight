# setup.ps1 - one-time setup for drone-cad-to-flight (Windows).
#
# You normally do NOT run this file directly: run setup.bat in the project
# folder (it starts this script with the right PowerShell settings):
#
#   cd C:\path\to\drone-cad-to-flight
#   setup.bat                  if you already have MATLAB R2026b
#   setup.bat -InstallMatlab   to also install MATLAB R2026b + toolboxes
#                              (terminal opened with "Run as administrator";
#                              needs a MathWorks license, e.g. university)
#
# To run it directly from PowerShell instead:
#   powershell -ExecutionPolicy Bypass -File tools\setup.ps1 [-InstallMatlab]

param([switch]$InstallMatlab)

$Release  = 'R2026b'
$Products = @('MATLAB', 'Simulink', 'Simscape', 'Simscape_Multibody', 'Simscape_Driveline')
$Root     = Split-Path $PSScriptRoot -Parent
$Matlab   = "C:\Program Files\MATLAB\$Release\bin\matlab.exe"

function Step($text) { Write-Host "`n== $text ==" -ForegroundColor Cyan }
function Ok($text)   { Write-Host "   OK   $text" -ForegroundColor Green }
function Bad($text)  { Write-Host "   FAIL $text" -ForegroundColor Red }

if (-not (Get-Command winget -ErrorAction SilentlyContinue)) {
    Bad "winget is missing. Install 'App Installer' from the Microsoft Store, then run setup.bat again."
    exit 1
}
$wingetArgs = @('-e', '--silent', '--accept-package-agreements', '--accept-source-agreements')

# ---------------------------------------------------------------- Python
Step 'Python 3.13 (64-bit, python.org build)'
$pyCandidates = @(
    "$env:LOCALAPPDATA\Programs\Python\Python313\python.exe",
    "C:\Program Files\Python313\python.exe"
)
$py = $pyCandidates | Where-Object { Test-Path $_ } | Select-Object -First 1
if ($py) {
    Ok "found $py"
} else {
    Write-Host '   installing Python 3.13 with winget ...'
    winget install --id Python.Python.3.13 --scope user @wingetArgs
    $py = $pyCandidates | Where-Object { Test-Path $_ } | Select-Object -First 1
    if ($py) { Ok "installed $py" } else { Bad 'Python install failed - install 3.13 64-bit from python.org by hand' }
}

# ------------------------------------------------------------------ Java
Step 'Java (Eclipse Temurin 21 JDK)'
$jdk = Get-ChildItem 'C:\Program Files\Eclipse Adoptium' -Directory -Filter 'jdk-21*' -ErrorAction SilentlyContinue |
       Select-Object -First 1
if ($jdk) {
    Ok "found $($jdk.FullName)"
} else {
    Write-Host '   installing Temurin 21 with winget ...'
    winget install --id EclipseAdoptium.Temurin.21.JDK @wingetArgs
    $jdk = Get-ChildItem 'C:\Program Files\Eclipse Adoptium' -Directory -Filter 'jdk-21*' -ErrorAction SilentlyContinue |
           Select-Object -First 1
    if ($jdk) { Ok "installed $($jdk.FullName)" } else { Bad 'Java install failed - get Temurin 21 from adoptium.net' }
}

# ---------------------------------------------------------------- MATLAB
Step "MATLAB $Release + Simulink, Simscape, Simscape Multibody, Simscape Driveline"
if ($InstallMatlab) {
    $mpm = Join-Path $env:TEMP 'mpm.exe'
    Write-Host '   downloading MATLAB Package Manager (mpm) ...'
    Invoke-WebRequest -Uri 'https://www.mathworks.com/mpm/win64/mpm' -OutFile $mpm
    Write-Host '   installing (several GB, can take a while; already installed products are skipped) ...'
    & $mpm install "--release=$Release" --products @Products
}
if (Test-Path $Matlab) {
    Ok "found $Matlab"
} else {
    Bad "MATLAB $Release not found."
    Write-Host '   Install it from mathworks.com (sign in with your university account),'
    Write-Host '   or right-click setup.bat > Run as administrator, with:  setup.bat -InstallMatlab'
    exit 1
}

# ------------------------------------------- check from inside MATLAB
Step 'Checking everything from inside MATLAB (first start can take a minute)'
& $Matlab -batch "cd('$Root'); addpath tools; checkSetup"
