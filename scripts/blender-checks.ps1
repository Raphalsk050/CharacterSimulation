# Headless checks of the Blender map editor add-on (no window, no user needed).
# Usage: scripts\blender-checks.ps1 [-Only roundtrip,live,ui] [-Quick]
#   roundtrip  every C++ level dumped to scene.json, imported, exported, saved, reopened, exported:
#              both exports must equal the source (tools\blender\tests\scene_diff.py rules)
#   live       live sync against `loco_tests serve-scene`: latency of move/create/delete/duplicate
#   ui         add-on operators, keymap, placement and panels run in a headless Blender
#   layout     the LocoLab workspace in a real window (monitor 2, minimised): editors, Inspector,
#              Place / Paint tool, drop from the Project area; leaves locolab_layout.png in the work dir
#   look       the terrain's look in Blender against the game's: where each painted layer of the
#              terrain demo shows, drawn by both from the same cameras (tests\ground_look_game.py)
#   -Quick     roundtrip on the small levels only
param(
    [string[]]$Only = @("roundtrip", "live", "ui", "layout", "look"),
    [switch]$Quick,
    [string]$Blender = "C:\Program Files (x86)\Steam\steamapps\common\Blender\blender.exe",
    [string]$Build = "C:\dev\_build\gta-loco"
)
$root = Split-Path $PSScriptRoot -Parent
$work = Join-Path $env:TEMP "loco_blender_checks"
New-Item -ItemType Directory -Force $work | Out-Null
$tests = Join-Path $Build "RelWithDebInfo\loco_tests.exe"
$failed = 0

# Prints Blender's "##" lines; the exit code goes to $script:blenderCode (returning it would mix it
# with the lines, and any line would then read as a failure).
function Invoke-Blender([string]$name, [string]$script, [string[]]$rest) {
    & $Blender -b --factory-startup --python-exit-code 3 --python (Join-Path $root $script) -- @rest 2>&1 |
        ForEach-Object { "$_" } | Where-Object { $_ -match '^##|Traceback|Error:' }
    $script:blenderCode = $LASTEXITCODE
    if ($script:blenderCode -ne 0) { "## blender-checks: $name exited with $($script:blenderCode)"; $script:failed++ }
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
    Invoke-Blender "roundtrip" "tools\blender\tests\roundtrip.py" (@((Join-Path $work "rt")) + $files)
}
if ($Only -contains "live") {
    Invoke-Blender "live" "tools\blender\tests\live_sync.py" @($tests, (Join-Path $Build "run"), (Join-Path $work "live"))
}
if ($Only -contains "ui") {
    Invoke-Blender "ui" "tools\blender\tests\ui_ops.py" @((Join-Path $work "ui"))
}
if ($Only -contains "look") {
    Invoke-Blender "look" "tools\blender\tests\ground_look_game.py" @((Join-Path $Build "RelWithDebInfo\loco_lab.exe"), (Join-Path $Build "run"), (Join-Path $work "look"))
}
if ($Only -contains "layout") {
    $dir = Join-Path $work "layout"
    New-Item -ItemType Directory -Force $dir | Out-Null
    $log = Join-Path $dir "blender.log"
    $errLog = Join-Path $dir "blender_err.log"
    $limit = if ($env:LOCO_TEST_LIMIT) { [int]$env:LOCO_TEST_LIMIT } else { 240 }
    $p = Start-Process -FilePath $Blender -PassThru -WindowStyle Minimized -RedirectStandardOutput $log -RedirectStandardError $errLog -ArgumentList @(
        "--factory-startup", "--enable-event-simulate", "-p", "1920", "0", "1920", "1040",
        "--python", "`"$(Join-Path $root 'tools\blender\tests\layout_gui.py')`"", "--", "`"$dir`"")
    if (-not $p.WaitForExit(($limit + 30) * 1000)) { $p.Kill(); "## blender-checks: layout hung, killed after $limit s" }
    Get-Content $log | Where-Object { $_ -match "^##|Traceback|Error:|^  File" }
    # A panel or header that raises while drawing only says so in the log: count it as a failure.
    $drawErrors = @(Get-Content $log, $errLog -ErrorAction SilentlyContinue | Where-Object { $_ -match "Python script error in" })
    if ($drawErrors.Count) {
        "## blender-checks: layout: $($drawErrors.Count) draw errors, first: $($drawErrors[0])"
        Get-Content $errLog -ErrorAction SilentlyContinue | Where-Object { $_ -match "Error|^  File" } | Select-Object -First 8
        $failed++
    }
    if ($p.ExitCode -ne 0 -or -not (Select-String -Path $log -Pattern '^## LAYOUT OK' -Quiet)) {
        "## blender-checks: layout exited with $($p.ExitCode)"; $failed++
    }
}
if ($failed) { "## blender-checks: $failed part(s) failed"; exit 1 }
"## blender-checks: all passed"
