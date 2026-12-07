# RoboForge Studio Pro v24.0 — 1-Click Windows Desktop Build Script
$ErrorActionPreference = "Stop"
$Root = Split-Path -Parent $PSScriptRoot
Set-Location $Root

Write-Host "[1/4] Building React + R3F frontend..." -ForegroundColor Cyan
Push-Location (Join-Path $Root "frontend-react")
npm run build
Pop-Location

Write-Host "[2/4] Checking PyInstaller in .venv..." -ForegroundColor Cyan
$Py = Join-Path $Root ".venv\Scripts\python.exe"
& $Py -m pip show pyinstaller | Out-Null
if ($LASTEXITCODE -ne 0) {
    Write-Host "Installing PyInstaller into .venv..." -ForegroundColor Yellow
    & $Py -m pip install pyinstaller
}

Write-Host "[3/4] Packaging dist\RoboForgeStudio\RoboForgeStudio.exe..." -ForegroundColor Cyan
& $Py -m PyInstaller --noconfirm (Join-Path $Root "RoboForgeStudio.spec")

Write-Host "[4/4] Creating portable ZIP dist\RoboForgeStudio_v24.0_Windows_Portable.zip..." -ForegroundColor Cyan
$ZipOut = Join-Path $Root "dist\RoboForgeStudio_v24.0_Windows_Portable.zip"
if (Test-Path $ZipOut) { Remove-Item $ZipOut -Force }
Compress-Archive -Path (Join-Path $Root "dist\RoboForgeStudio\*") -DestinationPath $ZipOut -CompressionLevel Optimal
Write-Host "DONE! Launch: dist\RoboForgeStudio\RoboForgeStudio.exe" -ForegroundColor Green
Write-Host "Portable ZIP: $ZipOut" -ForegroundColor Green
