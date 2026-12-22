# Robot Hospital — Windows install + desktop icon
# Run: double-click apps\install_windows.bat (or run this file in PowerShell)
$ErrorActionPreference = "Stop"
$Repo = Split-Path -Parent $PSScriptRoot
$Venv = Join-Path $env:USERPROFILE "moteus-env"
$Py   = Join-Path $Venv "Scripts\python.exe"
$Pyw  = Join-Path $Venv "Scripts\pythonw.exe"

Write-Host "Robot Hospital folder: $Repo"

if (-not (Test-Path $Py)) {
    Write-Host "No virtual environment yet, creating: $Venv"
    if (Get-Command py -ErrorAction SilentlyContinue) { py -3 -m venv $Venv }
    elseif (Get-Command python -ErrorAction SilentlyContinue) { python -m venv $Venv }
    else { throw "Python 3 not found. Install it from https://python.org (tick Add to PATH) and run this again." }
}

Write-Host "Installing packages..."
& $Py -m pip install --upgrade pip | Out-Null
& $Py -m pip install -e $Repo moteus-gui pyserial pyyaml
& $Py -c "import tkinter, hospital.gui; print('app check OK')"

$Desktop = [Environment]::GetFolderPath("Desktop")
$Lnk = Join-Path $Desktop "Robot Hospital.lnk"
$Shell = New-Object -ComObject WScript.Shell
$S = $Shell.CreateShortcut($Lnk)
$S.TargetPath = $Pyw
$S.Arguments = "-m hospital.gui"
$S.WorkingDirectory = $Repo
$S.IconLocation = (Join-Path $PSScriptRoot "hospital_icon.ico")
$S.Description = "Robot Hospital — moteus setup"
$S.Save()

Write-Host ""
Write-Host "Done! Double-click the 'Robot Hospital' icon on the desktop." -ForegroundColor Green
