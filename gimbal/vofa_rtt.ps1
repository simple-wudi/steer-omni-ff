# ============================================================================
#  Start an OpenOCD RTT server for VOFA+   (gimbal board, STM32F407)
# ============================================================================
#  What this does:
#    Connects over SWD, starts SEGGER RTT, and exposes RTT channel 0 as a TCP
#    port. VOFA+ connects to that port as a TCP client. No USB-TTL adapter and
#    no extra wires are needed -- only the normal SWDIO/SWCLK/GND.
#
#  Firmware requirement:
#    shoot.c must call RttSend() (writes 4 floats in VOFA+ JustFloat format to
#    RTT channel 0). Flash a build that contains it.
#
#  Usage:
#    powershell -ExecutionPolicy Bypass -File .\vofa_rtt.ps1
#    Keep this window open while watching VOFA+.
#
#  VOFA+ setup:
#    Data source : Network
#    Type        : TCP client
#    Address     : 127.0.0.1
#    Port        : 9090
#    Protocol    : JustFloat
#    Channels    : 9  ->  ch0 friction target, ch1 speed diff,
#                         ch2 left wheel,      ch3 right wheel,
#                         ch4 loader speed,    ch5 loader current,
#                         ch6 shoot rate,      ch7 loader angle,
#                         ch8 loader target speed (shoot_rate * 855)
# ============================================================================
#
#  IMPORTANT NOTES (learned the hard way):
#    1. The command order matters: 'rtt setup' only works while the target is
#       HALTED. So we do: init -> halt -> rtt setup -> rtt start -> resume.
#       If 'rtt setup' runs on a running target it fails with
#       "target not halted" and no data will ever flow.
#    2. Do NOT use 'rtt polling_interval' -- it crashes OpenOCD 0.12 with an
#       access violation (0xC0000005) on this build.
#    3. 'rtt setup' requires all three arguments: address, size AND the ID
#       string. The ID contains a space, so it is wrapped in Tcl braces
#       {SEGGER RTT}; plain double quotes get mangled by PowerShell.
# ============================================================================

$OCD = 'C:\msys64\mingw64\bin\openocd.exe'
$Cfg = 'C:\Users\user\Desktop\FF-s-Framework-main\gimbal\openocd_dap_varscope.cfg'

# TCP port that VOFA+ will connect to
$Port = 9090

# SWD clock in kHz.
#   500  = most stable, ~18 kB/s  -> 9 channels @200Hz = 8 kB/s, OK
#   1000 = this probe FAILS periodically at 1000: OpenOCD prints
#          "Polling target stm32f4x.cpu failed, trying to reexamine" and drops
#          RTT frames for tens of ms while it re-identifies the target.
#          Harmless to the motors, but it punches holes in the recorded data.
#   2000 = fastest, but this probe was unstable at 2000 before
# Keep this at 500 unless you have verified a higher rate is clean.
$Speed = 500

# RTT control block search window: the whole 128 KB SRAM. Searching by range
# means we never have to chase the _SEGGER_RTT address, which shifts whenever
# the firmware is rebuilt.
$RttScanAddr = '0x20000000'
$RttScanSize = '0x20000'
$RttId       = '{SEGGER RTT}'

if (-not (Test-Path $OCD)) { Write-Host "ERROR: openocd not found: $OCD" -ForegroundColor Red; exit 1 }
if (-not (Test-Path $Cfg)) { Write-Host "ERROR: config not found: $Cfg" -ForegroundColor Red; exit 1 }

Write-Host ''
Write-Host '  Starting OpenOCD RTT server' -ForegroundColor Cyan
Write-Host ("    SWD speed : {0} kHz" -f $Speed)
Write-Host ("    RTT scan  : {0} len {1}" -f $RttScanAddr, $RttScanSize)
Write-Host ("    TCP port  : {0}   <- point VOFA+ here (127.0.0.1, JustFloat)" -f $Port)
Write-Host ''
Write-Host '  A successful start prints:' -ForegroundColor DarkGray
Write-Host '    rtt: Control block found at 0x200080d8'
Write-Host '    Listening on port 9090 for rtt connections'
Write-Host ''
Write-Host '  Keep this window open. Press Ctrl+C to stop.' -ForegroundColor DarkYellow
Write-Host ''

$rttSetup = "rtt setup $RttScanAddr $RttScanSize $RttId"

# order matters: halt -> setup -> start -> resume -> serve
& $OCD -f $Cfg `
    -c "adapter speed $Speed" `
    -c 'init' `
    -c 'halt' `
    -c $rttSetup `
    -c 'rtt start' `
    -c 'resume' `
    -c "rtt server start $Port 0"

Write-Host ''
Write-Host '  OpenOCD exited.' -ForegroundColor Yellow
Write-Host ''
Write-Host '  If it said "control block not found":' -ForegroundColor DarkYellow
Write-Host '    1. Flash the build that contains RttSend(): in VSCode use'
Write-Host '       "download dap (build + flash)", NOT plain "download dap".'
Write-Host '    2. Check that build\shoot.o is newer than application\shoot\shoot.c.'
Write-Host ''
Write-Host '  If it said "target not halted" during rtt setup:' -ForegroundColor DarkYellow
Write-Host '    The board is running a build without RttSend(), or the order above'
Write-Host '    was altered. Reflash and try again.'
Write-Host ''
Write-Host '  If it said "unable to find a matching CMSIS-DAP device":' -ForegroundColor DarkYellow
Write-Host '    Replug the probe, use a rear USB port, try another cable, and close'
Write-Host '    VarScope (it may hold the probe).'
Write-Host ''
