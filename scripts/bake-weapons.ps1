# Bakes the weapon meshes in Blender from the shapes in src/world/Weapons.cpp, into assets/weapons.
# Run it after changing any weapon's shapes: the game draws a stale bake's code mesh instead (no
# holes) and the weapon_bakes test fails until it is redone.
# Usage: scripts\bake-weapons.ps1 [-Only rifle,pistol] [-NoBuild] [-Blender <blender.exe>]
param(
    [string]$Only = "",
    [switch]$NoBuild,
    [string]$Blender = "C:\Program Files (x86)\Steam\steamapps\common\Blender\blender.exe",
    [string]$Config = "RelWithDebInfo",
    [string]$BuildDir = "C:\dev\_build\gta-loco"
)
$root = Split-Path $PSScriptRoot -Parent
if (-not (Test-Path $Blender)) { "Blender not found at $Blender (pass -Blender)"; exit 1 }
if (-not $NoBuild) {
    & "$PSScriptRoot\build.ps1" -Config $Config -Target loco_tests -BuildDir $BuildDir
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
}
$exe = "$BuildDir\$Config\loco_tests.exe"
$recipes = "$BuildDir\weapon_recipes"
$out = "$root\assets\weapons"
New-Item -ItemType Directory -Force $out | Out-Null
& $exe weapons recipe $recipes | Where-Object { "$_" -match '^##' }
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
$ids = @()
if ($Only) { $ids = $Only.Split(",") | ForEach-Object { $_.Trim() } | Where-Object { $_ } }
& $Blender -b --factory-startup --python-exit-code 3 --python "$root\tools\blender\bake_weapons.py" -- $recipes $out @ids 2>&1 |
    ForEach-Object { "$_" } | Where-Object { $_ -match '^##|Error|Traceback' }
if ($LASTEXITCODE -ne 0) { "Blender exited with $LASTEXITCODE"; exit $LASTEXITCODE }
& $exe weapons check
exit $LASTEXITCODE
