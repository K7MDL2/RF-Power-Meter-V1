<#
.SYNOPSIS
Reproducible offline Teensy 4.1 firmware builder using only in-repo vendored libraries.

.EXAMPLE
.\build_firmware.ps1 -Target meter -Mode file
.\build_firmware.ps1 -Target rotator -Mode file
.\build_firmware.ps1 -Target meter -Mode default
#>
param(
    [Parameter(Mandatory = $true)]
    [ValidateSet("meter", "rotator")]
    [string]$Target,

    [ValidateSet("default", "file")]
    [string]$Mode = "file",

    [string]$BuildDir = ""
)

$ErrorActionPreference = "Stop"
$RepoRoot = Split-Path -Parent $MyInvocation.MyCommand.Path
$env:ARDUINO_DIRECTORIES_USER = $RepoRoot

$Fqbn = "teensy:avr:teensy41:usb=serial3,speed=600,opt=o2std,keys=en-us"
$RecoveryLib = Join-Path $RepoRoot "RFPM_Recovery"
$GuardLd = Join-Path $RecoveryLib "rfpm_teensy41_flash_guard.ld"

if ($Target -eq "meter") {
    $Sketch = Join-Path $RepoRoot "RF_Wattmeter_Teensy41_PCB_V1"
    $HexName = "RF_Wattmeter_Teensy41_PCB_V1.ino.hex"
    $FileFlags = "-D__IMXRT1062__ -DTEENSYDUINO=160 -DRFPM_METER_FILE_CONFIG -DRFPM_METER_UDP_MIGRATION -DRFPM_METER_UDP_RESTORE"
} else {
    $Sketch = Join-Path $RepoRoot "Teensy_UDP_Rotator_Controller\Rotor-Controller-UDP-Server"
    $HexName = "Rotor-Controller-UDP-Server.ino.hex"
    $FileFlags = "-D__IMXRT1062__ -DTEENSYDUINO=160 -DRFPM_ROTATOR_FILE_CONFIG -DRFPM_ROTATOR_UDP_MIGRATION -DRFPM_ROTATOR_UDP_RESTORE"
}

if (-not $BuildDir) {
    $BuildDir = Join-Path $RepoRoot "build\$Target-$Mode"
}

$ArgsList = @(
    "compile",
    "--fqbn", $Fqbn,
    "--library", $RecoveryLib,
    "--build-property", "recipe.hooks.postbuild.1.pattern=",
    "--build-path", $BuildDir
)

if ($Mode -eq "file") {
    $ArgsList += @(
        "--build-property", "build.flags.defs=$FileFlags",
        "--build-property", "build.flags.ld=-Wl,--gc-sections,--relax,--no-warn-rwx-segments -T{build.core.path}\imxrt1062_t41.ld -T$GuardLd"
    )
}

$ArgsList += $Sketch

Write-Host "Building $Target ($Mode) using vendored libraries in $RepoRoot\libraries ..."
& arduino-cli @ArgsList
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

if ($Mode -eq "file") {
    $HexPath = Join-Path $BuildDir $HexName
    $GuardScript = Join-Path $RepoRoot "Desktop_App\firmware_hex_guard.py"
    Write-Host "Running HEX address guard on $HexPath ..."
    & python $GuardScript $HexPath
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
}
