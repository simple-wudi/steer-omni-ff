param(
    [ValidateSet('chassis', 'gimbal', 'all')]
    [string]$Target = 'chassis'
)

$ErrorActionPreference = 'Stop'
$root = $PSScriptRoot

# Use the repo's bundled tools so cmake/ninja are found from any terminal.
$cmake = Join-Path $root '.tools\cmake\bin\cmake.exe'
$ninja = Join-Path $root '.tools\ninja\ninja.exe'
if (Test-Path -LiteralPath $cmake) { $env:CMAKE_PATH = $cmake }
if (Test-Path -LiteralPath $ninja) { $env:NINJA_PATH = $ninja }

$targets = if ($Target -eq 'all') { @('chassis', 'gimbal') } else { @($Target) }
$failed = $false

foreach ($t in $targets) {
    $proj = Join-Path $root "$t\scripts\project.ps1"
    if (-not (Test-Path -LiteralPath $proj)) {
        Write-Host "[error] missing $proj" -ForegroundColor Red
        $failed = $true
        continue
    }

    Write-Host "=== build $t ===" -ForegroundColor Cyan
    & powershell.exe -NoProfile -ExecutionPolicy Bypass -File $proj -Action build
    $code = $LASTEXITCODE
    if ($code -ne 0) {
        Write-Host "[error] $t build failed (exit code $code); any existing firmware may be stale" -ForegroundColor Red
        $failed = $true
        continue
    }

    $bin = if ($t -eq 'chassis') {
        Join-Path $root 'chassis\build\basic_framework.bin'
    } else {
        Join-Path $root 'gimbal\build\gimbal.bin'
    }

    if (Test-Path -LiteralPath $bin) {
        $i = Get-Item -LiteralPath $bin
        Write-Host ("[ok] {0}  {1}  {2} B" -f $i.Name, $i.LastWriteTime, $i.Length) -ForegroundColor Green
    } else {
        Write-Host "[error] not generated: $bin" -ForegroundColor Red
        $failed = $true
    }
}

if ($failed) { exit 1 } else { exit 0 }
