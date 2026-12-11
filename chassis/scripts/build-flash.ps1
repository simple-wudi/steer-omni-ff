[CmdletBinding()]
param(
    [switch]$BuildOnly,
    [switch]$FlashOnly
)

$ErrorActionPreference = 'Stop'

$ProjectRoot = Split-Path -Parent $PSScriptRoot          # ...\chassis
$BuildDir    = Join-Path $ProjectRoot 'build'
$Ninja       = Join-Path $ProjectRoot 'tools\ninja\ninja.exe'
$OpenOcd     = 'C:\msys64\mingw64\bin\openocd.exe'
$GccBin      = 'D:\arm-gnu-toolchain-15.3.rel1-mingw-w64-x86_64-arm-none-eabi\bin'
$Cfg         = Join-Path $ProjectRoot 'openocd_dap.cfg'

if (-not $FlashOnly) {
    if (-not (Test-Path -LiteralPath $Ninja)) { throw "Ninja not found: $Ninja" }
    $env:PATH = $GccBin + ';' + (Split-Path -Parent $Ninja) + ';' + $env:PATH

    Write-Host "[build] $Ninja -C $BuildDir"
    & $Ninja -C $BuildDir
    if ($LASTEXITCODE -ne 0) {
        throw "Build failed with exit code $LASTEXITCODE"
    }
}

if (-not $BuildOnly) {
    $bin = Join-Path $BuildDir 'basic_framework.bin'
    if (-not (Test-Path -LiteralPath $OpenOcd)) { throw "OpenOCD not found: $OpenOcd" }
    if (-not (Test-Path -LiteralPath $bin)) { throw "Firmware not found: $bin" }

    Write-Host "[flash] $OpenOcd"
    # A previous OpenOCD killed mid-operation can leave the DAPLink in a bad
    # state ("CMD_INFO failed"). Clear stale servers before opening it again.
    Get-Process openocd -ErrorAction SilentlyContinue | Stop-Process -Force
    Start-Sleep -Milliseconds 500
    Push-Location $ProjectRoot
    $oldEap = $ErrorActionPreference
    $ErrorActionPreference = 'Continue'
    try {
        $log = & $OpenOcd -f $Cfg -c "init" -c "reset halt" `
               -c "flash write_image erase build/basic_framework.bin 0x08000000" `
               -c "reset" -c "shutdown" 2>&1
    }
    finally {
        $ErrorActionPreference = $oldEap
        Pop-Location
    }

    $log | ForEach-Object { Write-Host $_ }
    if (-not ($log -match 'wrote .* bytes|verified .* bytes')) {
        throw "Flash did not report a successful write. Check the log above."
    }
    Write-Host "[ok] build + flash done."
}
