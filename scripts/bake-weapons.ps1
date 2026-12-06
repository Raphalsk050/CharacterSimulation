# Bakes the weapon models (rigged FBX files under -Models, assets\source\armas_fbx by default) into assets/weapons:
# the meshes per moving piece, the textures and the bones the game reads its grips and muzzle off.
# Which file each weapon is drawn from is in src/world/Weapons.cpp (SpecOf). Run it after changing
# that: the weapon_bakes test fails on a bake made for another recipe until it is redone.
# Usage: scripts\bake-weapons.ps1 [-Only rifle,pistol] [-NoBuild] [-Models <folder>] [-Blender <blender.exe>]
param(
    [string]$Only = "",
    [switch]$NoBuild,
    [string]$Models = "",
    [string]$Blender = "C:\Program Files (x86)\Steam\steamapps\common\Blender\blender.exe",
    [string]$Config = "RelWithDebInfo",
    [string]$BuildDir = "C:\dev\_build\gta-loco"
)
$root = Split-Path $PSScriptRoot -Parent
if (-not $Models) { $Models = "$root\assets\source\armas_fbx" }
if (-not (Test-Path $Models)) { "No weapon models at $Models (pass -Models)"; exit 1 }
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
& $Blender -b --factory-startup --python-exit-code 3 --python "$root\tools\blender\bake_weapons.py" -- $recipes $Models $out @ids 2>&1 |
    ForEach-Object { "$_" } | Where-Object { $_ -match '^##|Error|Traceback' }
if ($LASTEXITCODE -ne 0) { "Blender exited with $LASTEXITCODE"; exit $LASTEXITCODE }
& $exe weapons check
exit $LASTEXITCODE
