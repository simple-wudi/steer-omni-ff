param(
    [ValidateSet('chassis', 'gimbal')]
    [string]$Target = 'chassis',

    [ValidateSet('dap', 'stlink')]
    [string]$Probe = 'dap'
)

$ErrorActionPreference = 'Stop'
$root = $PSScriptRoot

if ($Target -eq 'gimbal' -and $Probe -eq 'stlink') {
    throw 'gimbal project has no download-stlink; use -Probe dap'
}

$cmake = Join-Path $root '.tools\cmake\bin\cmake.exe'
$ninja = Join-Path $root '.tools\ninja\ninja.exe'
if (Test-Path -LiteralPath $cmake) { $env:CMAKE_PATH = $cmake }
if (Test-Path -LiteralPath $ninja) { $env:NINJA_PATH = $ninja }

$proj = Join-Path $root "$Target\scripts\project.ps1"
if (-not (Test-Path -LiteralPath $proj)) {
    throw "missing $proj"
}

$action = if ($Probe -eq 'stlink') { 'download-stlink' } else { 'download-dap' }

Write-Host "=== flash $Target ($action) ===" -ForegroundColor Cyan
Write-Host "Connect DAPLink/ST-Link to the $Target board and power it first." -ForegroundColor Yellow

& powershell.exe -NoProfile -ExecutionPolicy Bypass -File $proj -Action $action
$code = $LASTEXITCODE

Write-Host ''
Write-Host "project.ps1 exit code: $code"

if ($code -eq 0) {
    Write-Host '[ok] flash command succeeded' -ForegroundColor Green
} else {
    Write-Host '[error] build or flash failed; check the log above' -ForegroundColor Red
}

exit $code
