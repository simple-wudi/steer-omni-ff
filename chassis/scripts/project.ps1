[CmdletBinding()]
param(
    [ValidateSet("configure", "build", "clean", "download-dap", "download-stlink", "download-jlink")]
    [string]$Action = "build",
    [ValidateSet("Debug", "Release", "RelWithDebInfo", "MinSizeRel")]
    [string]$BuildType = "Debug",
    [ValidateRange(0, 2)]
    [int]$SwerveTestStage = 0,
    # Skip the rebuild and flash the image already present under build/.
    # Needed on machines where only the bundled ninja is available (no cmake).
    [switch]$NoBuild
)

$ErrorActionPreference = "Stop"

$ProjectRoot = Split-Path -Parent $PSScriptRoot
$BuildDirectory = Join-Path $ProjectRoot "build"
$SwerveStageSpecified = $PSBoundParameters.ContainsKey("SwerveTestStage")
$TargetName = "basic_framework"
$FlashBaseAddress = "0x08000000"

function Find-Executable {
    param(
        [Parameter(Mandatory)]
        [string]$Name,
        [string[]]$EnvironmentVariables = @(),
        [string[]]$BundlePatterns = @()
    )

    $found = Find-ExecutableOrNull -Name $Name -EnvironmentVariables $EnvironmentVariables -BundlePatterns $BundlePatterns
    if ($found) {
        return $found
    }

    throw ("Tool not found: " + $Name + ". Add it to PATH or set: " + ($EnvironmentVariables -join ", "))
}

function Find-ExecutableOrNull {
    param(
        [Parameter(Mandatory)]
        [string]$Name,
        [string[]]$EnvironmentVariables = @(),
        [string[]]$BundlePatterns = @()
    )

    foreach ($variableName in $EnvironmentVariables) {
        $configuredPath = [Environment]::GetEnvironmentVariable($variableName)
        if ([string]::IsNullOrWhiteSpace($configuredPath)) {
            continue
        }

        if (Test-Path -LiteralPath $configuredPath -PathType Leaf) {
            return (Resolve-Path -LiteralPath $configuredPath).Path
        }

        $candidate = Join-Path $configuredPath $Name
        if (Test-Path -LiteralPath $candidate -PathType Leaf) {
            return (Resolve-Path -LiteralPath $candidate).Path
        }
    }

    $command = Get-Command $Name -ErrorAction SilentlyContinue | Select-Object -First 1
    if ($command) {
        return $command.Source
    }

    $bundleRoot = Join-Path $env:LOCALAPPDATA "stm32cube\bundles"
    foreach ($pattern in $BundlePatterns) {
        $matches = Get-ChildItem -Path (Join-Path $bundleRoot $pattern) -File -ErrorAction SilentlyContinue |
            Sort-Object FullName -Descending
        if ($matches) {
            return $matches[0].FullName
        }
    }

    return $null
}

function Get-BundledTool {
    param([Parameter(Mandatory)][string]$RelativePath)

    $candidate = Join-Path $ProjectRoot $RelativePath
    if (Test-Path -LiteralPath $candidate -PathType Leaf) {
        return (Resolve-Path -LiteralPath $candidate).Path
    }

    return $null
}

function Add-ToolDirectoryToPath {
    param([Parameter(Mandatory)][string]$Executable)

    $toolDirectory = Split-Path -Parent $Executable
    $pathEntries = $env:PATH -split [IO.Path]::PathSeparator
    if ($pathEntries -notcontains $toolDirectory) {
        $env:PATH = $toolDirectory + [IO.Path]::PathSeparator + $env:PATH
    }
}

function Get-ProjectTool {
    param([Parameter(Mandatory)][string]$RelativePath)

    $local = Get-BundledTool -RelativePath (Join-Path "tools" $RelativePath)
    if ($local) {
        return $local
    }

    # Shared toolchain for both boards (repo root .tools/, see .gitignore).
    $shared = Join-Path (Split-Path -Parent $ProjectRoot) (Join-Path ".tools" $RelativePath)
    if (Test-Path -LiteralPath $shared -PathType Leaf) {
        return (Resolve-Path -LiteralPath $shared).Path
    }

    return $null
}

function Get-CMake {
    $cmake = Get-ProjectTool -RelativePath "cmake\bin\cmake.exe"
    if ($cmake) {
        return $cmake
    }

    Find-ExecutableOrNull -Name "cmake.exe" -EnvironmentVariables @("CMAKE_PATH") -BundlePatterns @("cmake\*\bin\cmake.exe")
}

function Get-Ninja {
    $ninja = Get-ProjectTool -RelativePath "ninja\ninja.exe"
    if ($ninja) {
        return $ninja
    }

    Find-ExecutableOrNull -Name "ninja.exe" -EnvironmentVariables @("NINJA_PATH") -BundlePatterns @("ninja\*\bin\ninja.exe")
}

function Get-ArmGcc {
    Find-ExecutableOrNull -Name "arm-none-eabi-gcc.exe" -EnvironmentVariables @("ARM_GCC_PATH") -BundlePatterns @("gnu-tools-for-stm32\*\bin\arm-none-eabi-gcc.exe")
}

function Get-OpenOcd {
    $openOcd = Get-ProjectTool -RelativePath "OpenOCD-20231002-0.12.0\bin\openocd.exe"
    if ($openOcd) {
        return $openOcd
    }

    Find-Executable -Name "openocd.exe" -EnvironmentVariables @("OPENOCD_PATH")
}

function Reset-StaleCMakeCache {
    $cachePath = Join-Path $BuildDirectory "CMakeCache.txt"
    if (-not (Test-Path -LiteralPath $cachePath)) {
        return
    }

    $expectedRoot = [IO.Path]::GetFullPath($ProjectRoot).Replace("\", "/").TrimEnd("/")
    $cachedRootLine = Select-String -LiteralPath $cachePath -Pattern "^CMAKE_HOME_DIRECTORY:INTERNAL=" | Select-Object -First 1
    $cachedGeneratorLine = Select-String -LiteralPath $cachePath -Pattern "^CMAKE_GENERATOR:INTERNAL=" | Select-Object -First 1
    $cachedRoot = if ($cachedRootLine) { ($cachedRootLine.Line -split "=", 2)[1].Replace("\", "/").TrimEnd("/") } else { "" }
    $cachedGenerator = if ($cachedGeneratorLine) { ($cachedGeneratorLine.Line -split "=", 2)[1] } else { "" }

    if ($cachedRoot -eq $expectedRoot -and $cachedGenerator -eq "Ninja") {
        return
    }

    Write-Host "Project path or generator changed; clearing stale CMake cache."
    $resolvedBuild = [IO.Path]::GetFullPath($BuildDirectory).TrimEnd("\")
    $expectedBuild = [IO.Path]::GetFullPath((Join-Path $ProjectRoot "build")).TrimEnd("\")
    if ($resolvedBuild -ne $expectedBuild -or -not $resolvedBuild.StartsWith([IO.Path]::GetFullPath($ProjectRoot), [StringComparison]::OrdinalIgnoreCase)) {
        throw "Refusing to clean a build directory outside the project: $resolvedBuild"
    }

    Remove-Item -LiteralPath $cachePath -Force
    $cmakeFiles = Join-Path $BuildDirectory "CMakeFiles"
    if (Test-Path -LiteralPath $cmakeFiles) {
        Remove-Item -LiteralPath $cmakeFiles -Recurse -Force
    }
    foreach ($generatedFile in @("build.ninja", "rules.ninja", "Makefile", "cmake_install.cmake", "compile_commands.json")) {
        $generatedPath = Join-Path $BuildDirectory $generatedFile
        if (Test-Path -LiteralPath $generatedPath) {
            Remove-Item -LiteralPath $generatedPath -Force
        }
    }
}

function Configure-Project {
    $cmake = Get-CMake
    if (-not $cmake) {
        throw ("cmake.exe not found. Install CMake / extract chassis\tools\cmake.zip, or set CMAKE_PATH.`n" +
               "If build\build.ninja already exists, `"build`" works without cmake (bundled ninja only).")
    }

    $ninja = Get-Ninja
    if (-not $ninja) {
        throw "ninja.exe not found. Extract tools\ninja\ninja.zip or set NINJA_PATH."
    }

    $armGcc = Get-ArmGcc
    Add-ToolDirectoryToPath -Executable $ninja
    if ($armGcc) {
        Add-ToolDirectoryToPath -Executable $armGcc
    }

    New-Item -ItemType Directory -Path $BuildDirectory -Force | Out-Null
    Reset-StaleCMakeCache

    & $cmake -S $ProjectRoot -B $BuildDirectory -G Ninja "-DCMAKE_BUILD_TYPE=$BuildType" "-DCMAKE_MAKE_PROGRAM=$ninja" "-DSWERVE_TEST_STAGE=$SwerveTestStage"
    if ($LASTEXITCODE -ne 0) {
        throw "CMake configure failed with exit code: $LASTEXITCODE"
    }
}

function Build-Project {
    $cmake = Get-CMake

    if ($cmake) {
        Configure-Project
        & $cmake --build $BuildDirectory --parallel
        if ($LASTEXITCODE -ne 0) {
            throw "Build failed with exit code: $LASTEXITCODE"
        }
        return
    }

    # No cmake on this machine: keep using the existing build.ninja and only
    # rebuild what changed. This is the path the bundled ninja alone supports.
    if ($SwerveStageSpecified) {
        $cachedStage = Select-String -LiteralPath (Join-Path $BuildDirectory "CMakeCache.txt") -Pattern "^SWERVE_TEST_STAGE:STRING=$SwerveTestStage$" -Quiet -ErrorAction SilentlyContinue
        if (-not $cachedStage) {
            throw "CMake is required to change the configured half-swerve test stage."
        }
    }
    $ninja = Get-Ninja
    if (-not $ninja) {
        throw ("Neither cmake.exe nor ninja.exe was found.`n" +
               "Extract tools\ninja\ninja.zip, install CMake, or use -NoBuild to flash the existing image.")
    }

    $buildNinja = Join-Path $BuildDirectory "build.ninja"
    if (-not (Test-Path -LiteralPath $buildNinja -PathType Leaf)) {
        throw ("No cmake and no build\build.ninja to reuse.`n" +
               "Install CMake (or extract tools\cmake.zip) once to configure the project.")
    }

    $armGcc = Get-ArmGcc
    Add-ToolDirectoryToPath -Executable $ninja
    if ($armGcc) {
        Add-ToolDirectoryToPath -Executable $armGcc
    }

    Write-Host "[build] cmake not found; incremental build with ninja (no reconfigure)"
    Push-Location $ProjectRoot
    try {
        & $ninja -C $BuildDirectory
        if ($LASTEXITCODE -ne 0) {
            throw "Ninja build failed with exit code: $LASTEXITCODE"
        }
    }
    finally {
        Pop-Location
    }
}

function Clean-Project {
    if (-not (Test-Path -LiteralPath $BuildDirectory)) {
        return
    }

    $resolvedBuild = [IO.Path]::GetFullPath($BuildDirectory).TrimEnd("\")
    $expectedBuild = [IO.Path]::GetFullPath((Join-Path $ProjectRoot "build")).TrimEnd("\")
    if ($resolvedBuild -ne $expectedBuild) {
        throw "Refusing to delete a build directory outside the project: $resolvedBuild"
    }
    Remove-Item -LiteralPath $BuildDirectory -Recurse -Force
}

# Print which image is about to be flashed. Without this it is very easy to
# "flash successfully" and then debug the previous build by mistake.
function Get-FlashImage {
    param([Parameter(Mandatory)][string]$Path)

    if (-not (Test-Path -LiteralPath $Path -PathType Leaf)) {
        throw ("Firmware image not found: $Path`n" +
               "Build first (drop -NoBuild), or run the `"build`" task once.")
    }

    $image = Get-Item -LiteralPath $Path
    Write-Host ("[flash] image : {0} ({1} KB, {2:yyyy-MM-dd HH:mm:ss})" -f $image.FullName, [math]::Round($image.Length / 1KB, 1), $image.LastWriteTime)
    if ($image.LastWriteTime -lt (Get-Date).AddDays(-7)) {
        Write-Warning ("This image is {0:N1} days old; make sure it is the build you want." -f ((Get-Date) - $image.LastWriteTime).TotalDays)
    }
    return $image.FullName
}

# A killed OpenOCD can keep the probe claimed ("CMD_INFO failed"). Clear stale
# servers before opening the adapter again.
function Clear-StaleOpenOcd {
    $stale = Get-Process openocd -ErrorAction SilentlyContinue
    if ($stale) {
        Write-Host "[flash] stopping stale openocd process(es): $($stale.Id -join ', ')"
        $stale | Stop-Process -Force -ErrorAction SilentlyContinue
        Start-Sleep -Milliseconds 400
    }
}

function Download-WithOpenOcd {
    param([Parameter(Mandatory)][string]$ConfigFile)

    if (-not $NoBuild) {
        Build-Project
    }

    $imagePath = Get-FlashImage -Path (Join-Path $BuildDirectory "$TargetName.bin")
    $openOcd = Get-OpenOcd
    $config = Join-Path $ProjectRoot $ConfigFile
    if (-not (Test-Path -LiteralPath $config -PathType Leaf)) {
        throw "OpenOCD config not found: $config"
    }

    # OpenOCD treats backslashes in Tcl arguments as escapes, so use slashes.
    $openOcdImage = $imagePath.Replace("\", "/")
    $programCommand = "program {$openOcdImage} $FlashBaseAddress verify reset exit"

    Clear-StaleOpenOcd

    Write-Host "[flash] openocd: $openOcd"
    Write-Host "[flash] config : $config"
    Write-Host "[flash] cmd    : $programCommand"

    # OpenOCD writes its banner and progress to stderr. With
    # $ErrorActionPreference = "Stop", redirecting that stream turns the first
    # log line into a terminating NativeCommandError, which aborts the flash
    # before anything is written. Relax the preference for this call only.
    $previousPreference = $ErrorActionPreference
    $ErrorActionPreference = "Continue"
    $log = @()
    try {
        $log = & $openOcd -f $config -c $programCommand 2>&1 | ForEach-Object {
            # stderr lines arrive as ErrorRecord/RemoteException; keep the text only.
            $line = if ($_ -is [System.Management.Automation.ErrorRecord]) { $_.Exception.Message } else { "$_" }
            if ($line -notmatch '^System\.Management\.Automation\.') { $line }
        }
    }
    finally {
        $ErrorActionPreference = $previousPreference
    }

    $log | ForEach-Object { Write-Host $_ }

    $exitCode = $LASTEXITCODE
    if ($exitCode -ne 0) {
        throw ("OpenOCD download failed with exit code: $exitCode`n" +
               "Check, in order:`n" +
               "  1. ST-Link plugged in and the target board powered (OpenOCD prints target voltage, expect ~3.3 V);`n" +
               "  2. probe handshake alone:`n" +
               "       & '$openOcd' -f '$config' -c init -c `"reset halt`" -c shutdown`n" +
               "  3. SWDIO / SWCLK / GND wiring and the SWD connector.")
    }

    $logText = $log -join "`n"
    if ($logText -match '\*\* Verified OK \*\*') {
        Write-Host "[flash] verified OK, target reset."
    }
    elseif ($logText -notmatch 'Verified OK|verified .* bytes|shutdown command invoked') {
        Write-Warning "OpenOCD exited 0 but no verify/success marker was found; check the log above."
    }

    Write-Host "[flash] done."
}

function Download-WithJLink {
    if (-not $NoBuild) {
        Build-Project
    }

    $jFlash = Find-Executable -Name "JFlash.exe" -EnvironmentVariables @("JFLASH_PATH", "JLINK_PATH")
    $projectFile = Join-Path $ProjectRoot "stm32.jflash"
    $hexFile = Get-FlashImage -Path (Join-Path $BuildDirectory "$TargetName.hex")
    & $jFlash "-openprj$projectFile" "-open$hexFile,0x8000000" -auto -startapp -exit
    if ($LASTEXITCODE -ne 0) {
        throw "J-Flash download failed with exit code: $LASTEXITCODE"
    }
}

Push-Location $ProjectRoot
try {
    switch ($Action) {
        "configure" { Configure-Project }
        "build" { Build-Project }
        "clean" { Clean-Project }
        "download-dap" { Download-WithOpenOcd -ConfigFile "openocd_dap.cfg" }
        "download-stlink" { Download-WithOpenOcd -ConfigFile "openocd_stlink.cfg" }
        "download-jlink" { Download-WithJLink }
    }
}
finally {
    Pop-Location
}
