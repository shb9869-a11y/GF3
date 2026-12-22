# GF3 Lab — one-click install for Windows
# Run: double-click INSTALL_WINDOWS.bat in the GF3 folder.
# Installs Python 3.12 if needed, sets up two environments (lab\.venv and BodyTracker3D\.venv)
# and puts a "GF3 Lab" icon on the desktop. Safe to run again (it repairs what is missing).
$ErrorActionPreference = "Stop"
$Lab  = $PSScriptRoot
$Gf3  = Split-Path -Parent $Lab
$Bt3d = Join-Path $Lab "BodyTracker3D"

function Step($n, $text) { Write-Host ""; Write-Host "[$n/5] $text" -ForegroundColor Cyan }
function Run($exe, [string[]]$argv) {
    & $exe @argv
    if ($LASTEXITCODE -ne 0) { throw "failed: $exe $($argv -join ' ')" }
}
function Find-Python312 {
    $ErrorActionPreference = "Continue"
    if (Get-Command py -ErrorAction SilentlyContinue) {
        try {
            $p = & py -3.12 -c "import sys; print(sys.executable)" 2>$null
            if ($LASTEXITCODE -eq 0 -and $p) { return ($p | Select-Object -Last 1).Trim() }
        } catch { }
    }
    $c = Join-Path $env:LOCALAPPDATA "Programs\Python\Python312\python.exe"
    if (Test-Path $c) { return $c }
    return $null
}

Write-Host "GF3 Lab installer — folder: $Gf3" -ForegroundColor Green

Step 1 "Python 3.12"
$Py = Find-Python312
if (-not $Py) {
    if (Get-Command winget -ErrorAction SilentlyContinue) {
        Write-Host "Python 3.12 not found — installing it with winget (accept any prompts)..."
        winget install -e --id Python.Python.3.12 --scope user --accept-package-agreements --accept-source-agreements
        $Py = Find-Python312
    }
}
if (-not $Py) {
    throw "Python 3.12 is needed. Install it from https://www.python.org/downloads/release/python-31210/ (tick 'Add python.exe to PATH'), then run this installer again."
}
Write-Host "Python: $Py"

Step 2 "Lab environment (Robot Hospital, tview, GF3 Control)"
$Venv = Join-Path $Lab ".venv"
$VPy  = Join-Path $Venv "Scripts\python.exe"
if (-not (Test-Path $VPy)) { Run $Py @("-m", "venv", $Venv) }
Run $VPy @("-m", "pip", "install", "--upgrade", "pip")
Run $VPy @("-m", "pip", "install", "-r", (Join-Path $Lab "requirements-lab.txt"))
Run $VPy @("-m", "pip", "install", "-e", (Join-Path $Lab "robot-hospital"))

Step 3 "Camera tracking environment (BodyTracker3D — several minutes the first time)"
$BVenv = Join-Path $Bt3d ".venv"
$BPy   = Join-Path $BVenv "Scripts\python.exe"
if (-not (Test-Path $BPy)) { Run $Py @("-m", "venv", $BVenv) }
Run $BPy @("-m", "pip", "install", "--upgrade", "pip")
Run $BPy @("-m", "pip", "install", "-r", (Join-Path $Bt3d "requirements.txt"))

Step 4 "Check"
Run $VPy @("-c", "import tkinter, moteus, moteus_gui, serial, yaml, numpy, matplotlib, cv2, websockets, hospital; print('lab environment OK')")
Run $BPy @("-c", "import cv2, mediapipe, ultralytics, websockets; print('camera environment OK')")

Step 5 "Desktop icon"
$Desktop = [Environment]::GetFolderPath("Desktop")
$Lnk = Join-Path $Desktop "GF3 Lab.lnk"
$Shell = New-Object -ComObject WScript.Shell
$S = $Shell.CreateShortcut($Lnk)
$S.TargetPath = Join-Path $Venv "Scripts\pythonw.exe"
$S.Arguments = "`"$(Join-Path $Lab 'gf3_lab.py')`""
$S.WorkingDirectory = $Lab
$S.IconLocation = (Join-Path $Lab "gf3_lab.ico")
$S.Description = "GF3 Lab — motor setup and control experiments"
$S.Save()

Write-Host ""
Write-Host "Done! Double-click 'GF3 Lab' on the desktop." -ForegroundColor Green
