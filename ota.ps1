<#
.SYNOPSIS
    CH582F Bluetooth OTA entry point (PowerShell version of ota.cmd).

.DESCRIPTION
    No arguments : build the OTA image from the current sources, then upgrade
                   the first board found by the scan (no manual selection).
    -Select     : same, but list the paired advertising boards and ask which
                   one to upgrade.

    Other switches match ota.cmd:
      -UsbDebug  build the OTA + USB debug image (board enumerates as a COM port)
      -ScanOnly  list upgradable boards only (no build, no connection)
      -Probe     verify connection and GATT reads only (no build, no upgrade)
      -CheckOnly build and validate the OTA package without using Bluetooth
      -NoBuild   skip the build and use obj/CH582F.ota (or -Image)
      -Image     path to the OTA package (default obj/CH582F.ota)
      -Pause     wait for a key press before closing the window

    This file is intentionally ASCII-only so that Windows PowerShell 5.1 and
    PowerShell 7 both parse it without depending on the file encoding.

.EXAMPLE
    .\ota.ps1
.EXAMPLE
    .\ota.ps1 -Select
.EXAMPLE
    .\ota.ps1 -UsbDebug
#>
[CmdletBinding()]
param(
    [Alias('Manual')]
    [switch]$Select,
    [switch]$UsbDebug,
    [switch]$ScanOnly,
    [switch]$Probe,
    [switch]$CheckOnly,
    [switch]$NoBuild,
    [string]$Image,
    [switch]$Pause
)

$ErrorActionPreference = 'Stop'
Set-Location -LiteralPath $PSScriptRoot
$OutputEncoding = [System.Text.Encoding]::UTF8
[Console]::OutputEncoding = [System.Text.Encoding]::UTF8
$env:PYTHONIOENCODING = 'utf-8'

# ---- Locate Python 3 ----
$pythonExe = $null
$pythonPrefix = @()
foreach ($candidate in 'python', 'python3') {
    $found = Get-Command $candidate -ErrorAction SilentlyContinue
    if ($found) {
        $pythonExe = $found.Source
        break
    }
}
if (-not $pythonExe) {
    $launcher = Get-Command 'py' -ErrorAction SilentlyContinue
    if ($launcher) {
        $pythonExe = $launcher.Source
        $pythonPrefix = @('-3')
    }
}
if (-not $pythonExe) {
    Write-Host 'Python 3 was not found. Install Python 3.11+ and make sure python is on PATH.' -ForegroundColor Red
    exit 1
}

$buildScript = Join-Path $PSScriptRoot 'build.ps1'
$flashScript = Join-Path $PSScriptRoot 'tools\ota_flash.py'
if (!(Test-Path -LiteralPath $flashScript -PathType Leaf)) {
    Write-Host "Missing upgrade script: $flashScript" -ForegroundColor Red
    exit 1
}

# ---- Build (same rule as ota.cmd: --scan-only and --probe skip the build) ----
$needsBuild = -not ($ScanOnly -or $Probe -or $NoBuild)
if ($needsBuild) {
    if (!(Test-Path -LiteralPath $buildScript -PathType Leaf)) {
        Write-Host "Missing build script: $buildScript" -ForegroundColor Red
        exit 1
    }
    $buildArgs = @('-OTA')
    if ($UsbDebug) {
        $buildArgs += '-UsbDebug'
    }
    Write-Host '==> Building OTA firmware...' -ForegroundColor Cyan
    try {
        # Run build.ps1 in its own Windows PowerShell process, exactly like
        # build.cmd does, so this script's scope cannot interfere with it.
        $windowsPowerShell = Get-Command 'powershell.exe' -ErrorAction SilentlyContinue
        if ($windowsPowerShell) {
            & $windowsPowerShell.Source -NoProfile -ExecutionPolicy Bypass -File $buildScript @buildArgs
            if ($LASTEXITCODE -ne 0) {
                throw "build.ps1 exited with code $LASTEXITCODE"
            }
        }
        else {
            & $buildScript @buildArgs
        }
    }
    catch {
        Write-Host "Build failed: $($_.Exception.Message)" -ForegroundColor Red
        exit 1
    }
    Write-Host ''
}

# ---- Assemble the upgrade arguments ----
$flashArgs = @('-u', $flashScript)
if ($Image) {
    $flashArgs += $Image
}
if ($ScanOnly) {
    $flashArgs += '--scan-only'
}
elseif ($Probe) {
    $flashArgs += '--probe'
}
elseif ($CheckOnly) {
    $flashArgs += '--check-only'
}
elseif (-not $Select) {
    # Default: upgrade the first scanned board. -Select keeps the interactive prompt.
    $flashArgs += '--first'
}

if (-not ($ScanOnly -or $Probe -or $CheckOnly)) {
    Write-Host '==> OTA: keep the board awake (shake it), move the magnet away, disconnect the phone.' -ForegroundColor Cyan
}

& $pythonExe @pythonPrefix @flashArgs
$result = $LASTEXITCODE

Write-Host ''
if ($result -eq 0) {
    Write-Host '==> Done.' -ForegroundColor Green
}
else {
    Write-Host "==> Failed (exit code $result)." -ForegroundColor Red
}

if ($Pause) {
    Read-Host 'Press Enter to close'
}
exit $result
