# Builds and runs the headless e2e tests. Prints one line per check (no window, no images).
# Usage: scripts\test.ps1 [-Filter jog] [-NoBuild] [-FailOnly]
# Progress of a run under way: C:\dev\_build\gta-loco\run\test_progress.log
param(
    [string]$Filter = "",
    [switch]$NoBuild,
    [switch]$FailOnly,
    [string]$Config = "RelWithDebInfo",
    [string]$BuildDir = "C:\dev\_build\gta-loco"
)
if (-not $NoBuild) {
    & "$PSScriptRoot\build.ps1" -Config $Config -Target loco_tests -BuildDir $BuildDir
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
}
New-Item -ItemType Directory -Force "$BuildDir\run" | Out-Null
Push-Location "$BuildDir\run"
try {
    # Also written as it runs: the run prints nothing here until it ends, so look at the log to
    # see how far a long run (the whole suite) has got.
    $out = & "$BuildDir\$Config\loco_tests.exe" run $Filter 2>&1 | Tee-Object -FilePath "$BuildDir\run\test_progress.log"
    $code = $LASTEXITCODE
} finally { Pop-Location }
$lines = $out | ForEach-Object { "$_" } | Where-Object { $_ -match '^##' }
if ($FailOnly) { $lines = $lines | Where-Object { $_ -match 'FAIL|^## ---|====' } }
$lines
if ($code -ne 0 -and -not ($lines -match '====')) { "TEST PROCESS EXITED WITH $code (crash?)"; $out | Select-Object -Last 15 }
exit $code
