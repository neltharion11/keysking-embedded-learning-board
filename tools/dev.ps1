[CmdletBinding()]
param(
    [switch]$BuildOnly,
    [switch]$FlashOnly,
    [switch]$MonitorOnly,
    [string]$BuildType = "Debug",
    [string]$Port,
    [int]$BaudRate = 115200,
    [int]$MonitorSeconds = 0
)

$ErrorActionPreference = "Stop"

$projectRoot = Split-Path -Parent $PSScriptRoot
$localAppData = [Environment]::GetFolderPath("LocalApplicationData")

$cmakeExe = Join-Path $localAppData "stm32cube\bundles\cmake\4.2.3+st.1\bin\cmake.exe"
$ninjaDir = Join-Path $localAppData "stm32cube\bundles\ninja\1.13.2+st.1\bin"
$gccDir = Join-Path $localAppData "stm32cube\bundles\gnu-tools-for-stm32\14.3.1+st.2\bin"
$programmerCli = Join-Path $localAppData "stm32cube\bundles\programmer\2.22.0+st.1\bin\STM32_Programmer_CLI.exe"
$buildDir = Join-Path $projectRoot "build\$BuildType"
$monitorScript = Join-Path $PSScriptRoot "serial_monitor.ps1"
$toolchainFile = Join-Path $projectRoot "cmake\gcc-arm-none-eabi.cmake"

if (-not (Test-Path $cmakeExe)) {
    throw "cmake not found: $cmakeExe"
}

if (-not (Test-Path $programmerCli)) {
    throw "STM32_Programmer_CLI not found: $programmerCli"
}

$env:Path = "$($cmakeExe | Split-Path -Parent);$ninjaDir;$gccDir;$($programmerCli | Split-Path -Parent);$env:Path"

function Assert-LastExitCode {
    param(
        [string]$Step
    )

    if ($LASTEXITCODE -ne 0) {
        throw "$Step failed with exit code $LASTEXITCODE"
    }
}

function Resolve-SerialPort {
    param(
        [string]$PreferredPort,
        [string]$CliPath
    )

    if ($PreferredPort) {
        return $PreferredPort
    }

    $cliOutput = & $CliPath -l | Out-String
    $match = [regex]::Match($cliOutput, 'Port:\s*(COM\d+)')
    if ($match.Success) {
        return $match.Groups[1].Value
    }

    throw "No serial port detected. Pass -Port COMx explicitly."
}

function Configure-Project {
    & $cmakeExe -S $projectRoot -B $buildDir -G Ninja "-DCMAKE_BUILD_TYPE=$BuildType" "-DCMAKE_TOOLCHAIN_FILE=$toolchainFile"
    Assert-LastExitCode "CMake configure"
}

function Build-Project {
    & $cmakeExe --build $buildDir
    Assert-LastExitCode "CMake build"
}

function Flash-Project {
    & $cmakeExe --build $buildDir --target flash
    Assert-LastExitCode "CMake flash"
}

$shouldBuild = -not $FlashOnly -and -not $MonitorOnly
$shouldFlash = -not $BuildOnly -and -not $MonitorOnly
$shouldMonitor = -not $BuildOnly

if ($MonitorOnly) {
    $shouldBuild = $false
    $shouldFlash = $false
    $shouldMonitor = $true
}

if ($shouldBuild) {
    Configure-Project
    Build-Project
}

if ($shouldFlash) {
    Flash-Project
}

if ($shouldMonitor) {
    $resolvedPort = Resolve-SerialPort -PreferredPort $Port -CliPath $programmerCli
    & powershell -ExecutionPolicy Bypass -File $monitorScript -Port $resolvedPort -BaudRate $BaudRate -DurationSeconds $MonitorSeconds
    Assert-LastExitCode "Serial monitor"
}
