[CmdletBinding()]
param()

$ErrorActionPreference = "Stop"

$projectRoot = Split-Path -Parent $MyInvocation.MyCommand.Path
$flutterMain = Join-Path $projectRoot "lib\\main.dart"
$flutterPubspec = Join-Path $projectRoot "pubspec.yaml"
$flutterAnalysis = Join-Path $projectRoot "analysis_options.yaml"
$flutterCmd = Get-Command flutter -ErrorAction SilentlyContinue
$candidateFlutter = @(
    "D:\\flutter\\flutter_windows_3.41.7-stable\\flutter\\bin\\flutter.bat",
    "D:\\flutter\\bin\\flutter.bat"
) | Where-Object { Test-Path $_ } | Select-Object -First 1

if ($flutterCmd) {
    $flutterExe = $flutterCmd.Source
} elseif ($candidateFlutter) {
    $flutterExe = $candidateFlutter
} else {
    throw "Flutter SDK not found. Add Flutter to PATH or update init_flutter_project.ps1 with your flutter.bat path."
}

$mainContent = Get-Content -Raw -Path $flutterMain
$pubspecContent = Get-Content -Raw -Path $flutterPubspec
$analysisContent = Get-Content -Raw -Path $flutterAnalysis

if (-not (Test-Path (Join-Path $projectRoot ".metadata"))) {
    & $flutterExe create --platforms=android,ios .
    if ($LASTEXITCODE -ne 0) {
        throw "flutter create failed with exit code $LASTEXITCODE"
    }
}

Set-Content -Path $flutterMain -Value $mainContent -NoNewline
Set-Content -Path $flutterPubspec -Value $pubspecContent -NoNewline
Set-Content -Path $flutterAnalysis -Value $analysisContent -NoNewline

Write-Host "Flutter project initialized. Next steps:"
Write-Host "  flutter pub get"
Write-Host "  flutter run"
