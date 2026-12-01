# Build the cadence application and produce both artefacts:
#   bin\simpleBlePeripheral_phy6222.hexf  -> UART flash image (PhyWrite)
#   bin\app_ota.bin                       -> image pushed by phyOTA / otadongle
# Usage:  powershell -ExecutionPolicy Bypass -File tools\package_ota.ps1
$ErrorActionPreference = "Continue"
$root = Split-Path -Parent $PSScriptRoot
Set-Location $root

$python = "C:\Python315\python.exe"
if (-not (Test-Path $python)) { $python = "python" }

& powershell -ExecutionPolicy Bypass -File "$PSScriptRoot\build.ps1"

Write-Host "HEXF"
& $python "$PSScriptRoot\hex2hexf.py" ".\bin\simpleBlePeripheral.hex" ".\bin\simpleBlePeripheral_phy6222.hexf"
if ($LASTEXITCODE -ne 0) { throw "hex2hexf failed" }

Write-Host "OTA BIN"
& $python "$PSScriptRoot\make_ota_bin.py" ".\bin\simpleBlePeripheral.hex" ".\bin\app_ota.bin"
if ($LASTEXITCODE -ne 0) { throw "make_ota_bin failed" }

Write-Host "OTA HEX (for the phyOTA phone app)"
& $python "$PSScriptRoot\make_ota_bin.py" ".\bin\simpleBlePeripheral.hex" ".\bin\app_ota.hex"
if ($LASTEXITCODE -ne 0) { throw "make_ota_bin (hex) failed" }

Write-Host "done"
exit 0
