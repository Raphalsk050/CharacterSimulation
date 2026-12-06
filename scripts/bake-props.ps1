# Bakes the props drawn from a model file (assets/props/recipes.json: the loot bag...) into
# assets/props: the mesh in the weapons' .wmesh format, its materials and textures.
# Usage: scripts\bake-props.ps1 [-Only duffel_heavy_black] [-Models <folder>] [-Blender <blender.exe>]
param(
    [string]$Only = "",
    [string]$Models = "",
    [string]$Blender = "C:\Program Files (x86)\Steam\steamapps\common\Blender\blender.exe"
)
$root = Split-Path $PSScriptRoot -Parent
if (-not $Models) { $Models = "$root\assets\source\mochilas_fbx" }
if (-not (Test-Path $Models)) { "No prop models at $Models (pass -Models)"; exit 1 }
if (-not (Test-Path $Blender)) { "Blender not found at $Blender (pass -Blender)"; exit 1 }
$out = "$root\assets\props"
$ids = @()
if ($Only) { $ids = $Only.Split(",") | ForEach-Object { $_.Trim() } | Where-Object { $_ } }
& $Blender -b --factory-startup --python-exit-code 3 --python "$root\tools\blender\bake_props.py" -- "$out\recipes.json" $Models $out @ids 2>&1 |
    ForEach-Object { "$_" } | Where-Object { $_ -match '^##|Error|Traceback' }
if ($LASTEXITCODE -ne 0) { "Blender exited with $LASTEXITCODE"; exit $LASTEXITCODE }
