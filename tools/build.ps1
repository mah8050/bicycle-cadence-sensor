# CLI build for simpleBlePeripheral (armcc/armlink/fromelf).
# Usage:  powershell -ExecutionPolicy Bypass -File tools\build.ps1
$ErrorActionPreference = "Continue"
$root = Split-Path -Parent $PSScriptRoot
Set-Location $root

$armcc   = "C:\Keil_v5\ARM\ARM5\bin\armcc.exe"
$armasm  = "C:\Keil_v5\ARM\ARM5\bin\armasm.exe"
$armlink = "C:\Keil_v5\ARM\ARM5\bin\armlink.exe"
$fromelf = "C:\Keil_v5\ARM\ARM5\bin\fromelf.exe"

$inc = @(
 "..\..\..\components\inc","..\..\..\components\ble\controller","..\..\..\components\osal\include",
 "..\..\..\components\common","..\..\..\components\ble\include","..\..\..\components\ble\hci",
 "..\..\..\components\ble\host","..\..\..\components\Profiles\ota","..\..\..\components\Profiles\ota_app",
 "..\..\..\components\Profiles\DevInfo","..\..\..\components\Profiles\SimpleProfile",
 "..\..\..\components\Profiles\Roles",".\source","..\..\..\components\libraries\crc16",
 "..\..\..\components\driver\watchdog","..\..\..\components\driver\clock","..\..\..\components\arch\cm0",
 "..\..\..\components\driver\pwrmgr","..\..\..\components\driver\uart","..\..\..\components\driver\gpio",
 "..\..\..\components\driver\timer","..\..\..\misc","..\..\..\components\driver\log",
 "..\..\..\components\libraries\cliface","..\..\..\components\driver\key","..\..\..\components\driver\pwm",
 "..\..\..\components\driver\flash","..\..\..\components\libraries\fs","..\..\..\components\driver\led_light",
 "..\..\..\components\libraries\crypto\aes",
 "..\..\..\components\libraries\crypto\interfaces\crypto",
 "..\..\..\components\libraries\crypto",
 "C:\KeilPacks\ARM\CMSIS\5.7.0\CMSIS\Core\Include",
 "C:\KeilPacks\ARM\CMSIS\5.7.0\Device\ARM\ARMCM0\Include",".\RTE\_Target_1"
)
$defs = @("CFG_CP","OSAL_CBTIMER_NUM_TASKS=1","MTU_SIZE=247","HOST_CONFIG=4","HCI_TL_NONE=1",
 "ENABLE_LOG_ROM_=0","_BUILD_FOR_DTM_=0","DEBUG_INFO=0","DBG_ROM_MAIN=0","APP_CFG=0",
 "OSALMEM_METRICS=0","PHY_MCU_TYPE=MCU_BUMBEE_M0","CFG_SLEEP_MODE=PWR_MODE_SLEEP",
 "CFG_HCLK_DYNAMIC_CHANGE=0","DEF_GAPBOND_MGR_ENABLE=0","USE_FS=0","MAX_NUM_LL_CONN=1",
 "GATT_MAX_NUM_CONN=MAX_NUM_LL_CONN+1","ADV_NCONN_CFG=0x01","ADV_CONN_CFG=0x02","SCAN_CFG=0x04",
 "INIT_CFG=0x08","BROADCASTER_CFG=0x01","OBSERVER_CFG=0x02","PERIPHERAL_CFG=0x04","CENTRAL_CFG=0x08",
 "CFG_FLASH=1024","CFG_OTA_BANK_MODE=OTA_SINGLE_BANK","USE_FCT=0","CFG_MTU_23=0")
$incArgs = $inc  | ForEach-Object { "-I"; $_ }
$defArgs = $defs | ForEach-Object { "-D"; $_ }
$base = @("--c99","-c","--cpu","Cortex-M0","-D__MICROLIB","--li","-g","-O3","--apcs=interwork","--split_sections") + $incArgs + $defArgs

$sources = @(
 ".\main.c",
 "..\..\..\components\driver\uart\uart.c",
 "..\..\..\components\driver\clock\clock.c",
 "..\..\..\components\driver\gpio\gpio.c",
 "..\..\..\components\driver\timer\timer.c",
 "..\..\..\components\driver\watchdog\watchdog.c",
 "..\..\..\components\driver\pwrmgr\pwrmgr.c",
 "..\..\..\components\driver\log\my_printf.c",
 "..\..\..\components\driver\key\key.c",
 "..\..\..\components\driver\pwm\pwm.c",
 "..\..\..\components\osal\snv\osal_snv.c",
 "..\..\..\components\driver\flash\flash.c",
 "..\..\..\components\driver\led_light\led_light.c",
 "..\..\..\components\Profiles\Roles\gap.c",
 "..\..\..\components\Profiles\Roles\gapbondmgr.c",
 "..\..\..\components\Profiles\Roles\gapgattserver.c",
 "..\..\..\components\Profiles\Roles\peripheral.c",
 "..\..\..\components\Profiles\GATT\gattservapp.c",
 "..\..\..\components\profiles\ota_app\ota_app_service.c",
 ".\source\sbpProfile_ota.c",
 "..\..\..\components\Profiles\DevInfo\devinfoservice.c",
 "..\..\..\misc\jump_table.c",
 ".\source\OSAL_SimpleBLEPeripheral.c",
 ".\source\simpleBLEPeripheral.c",
 ".\source\SimpleBLEPeripheral_Main.c",
 ".\RTE\Device\ARMCM0\system_ARMCM0.c"
)

New-Item -ItemType Directory -Force -Path .\Objects, .\bin, .\Listings | Out-Null

foreach ($src in $sources) {
    $name = [System.IO.Path]::GetFileNameWithoutExtension($src).ToLower()
    $obj  = ".\Objects\$name.o"
    Write-Host "CC  $src"
    $out = & $armcc @base "-o" $obj $src 2>&1
    if ($LASTEXITCODE -ne 0) { $out | Write-Host; throw "compile failed: $src" }
}

Write-Host "AS  .\RTE\Device\ARMCM0\startup_ARMCM0.s"
& $armasm --cpu Cortex-M0 --pd "__MICROLIB SETA 1" -o ".\Objects\startup_armcm0.o" ".\RTE\Device\ARMCM0\startup_ARMCM0.s"
if ($LASTEXITCODE -ne 0) { throw "assemble failed: startup_ARMCM0.s" }

Write-Host "LINK"
& $armlink --via .\Objects\simpleBlePeripheral.lnp 2>&1 | ForEach-Object { Write-Host $_ }
if ($LASTEXITCODE -ne 0) { throw "link failed" }

Write-Host "HEX"
& $fromelf --i32combined --output .\bin\simpleBlePeripheral.hex .\Objects\simpleBlePeripheral.axf
Write-Host "done"
exit 0
