# Headless checks of the Blender map editor add-on (no window, no user needed).
# Usage: scripts\blender-checks.ps1 [-Only roundtrip,live,ui] [-Quick]
#   roundtrip  every C++ level dumped to scene.json, imported, exported, saved, reopened, exported:
#              both exports must equal the source (tools\blender\tests\scene_diff.py rules)
#   live       live sync against `loco_tests serve-scene`: latency of move/create/delete/duplicate
#   ui         add-on operators, keymap, placement and panels run in a headless Blender
#   -Quick     roundtrip on the small levels only
param(
    [string[]]$Only = @("roundtrip", "live", "ui"),
    [switch]$Quick,
    [string]$Blender = "C:\Program Files (x86)\Steam\steamapps\common\Blender\blender.exe",
    [string]$Build = "C:\dev\_build\gta-loco"
)
$root = Split-Path $PSScriptRoot -Parent
$work = Join-Path $env:TEMP "loco_blender_checks"
New-Item -ItemType Directory -Force $work | Out-Null
$tests = Join-Path $Build "RelWithDebInfo\loco_tests.exe"
$failed = 0

function Invoke-Blender([string]$script, [string[]]$rest) {
    & $Blender -b --factory-startup --python-exit-code 3 --python (Join-Path $root $script) -- @rest 2>&1 |
        ForEach-Object { "$_" } | Where-Object { $_ -match '^##|Traceback|Error:' }
    return $LASTEXITCODE
}

if ($Only -contains "roundtrip") {
    $kinds = if ($Quick) { @("police", "range", "water", "flat") } else { @("animation", "city", "police", "range", "water", "forest", "vehicle", "flat") }
    $files = @()
    Push-Location (Join-Path $Build "run")
    foreach ($k in $kinds) {
        $out = Join-Path $work "$k.json"
        & $tests dump-level $k $out | Out-Null
        $files += $out
    }
    Pop-Location
    $files += (Join-Path $root "assets\maps\blender_demo\scene.json")
    if (-not $Quick -and (Test-Path (Join-Path $root "assets\maps\test_level\scene.json"))) { $files += (Join-Path $root "assets\maps\test_level\scene.json") }
    $code = Invoke-Blender "tools\blender\tests\roundtrip.py" (@((Join-Path $work "rt")) + $files)
    if ($code -ne 0) { $failed++ }
}
if ($Only -contains "live") {
    $code = Invoke-Blender "tools\blender\tests\live_sync.py" @($tests, (Join-Path $Build "run"), (Join-Path $work "live"))
    if ($code -ne 0) { $failed++ }
}
if ($Only -contains "ui") {
    $code = Invoke-Blender "tools\blender\tests\ui_ops.py" @((Join-Path $work "ui"))
    if ($code -ne 0) { $failed++ }
}
if ($failed) { "## blender-checks: $failed part(s) failed"; exit 1 }
"## blender-checks: all passed"
