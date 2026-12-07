# Exports a .blend map using the LocoLab REX pipeline (scene.json + .wmesh + textures).
# Usage: scripts\export-map.ps1 -Blend assets\maps\blender_demo\demo.blend -Out assets\maps\blender_demo
param(
    [Parameter(Mandatory = $true)][string]$Blend,
    [Parameter(Mandatory = $true)][string]$Out,
    [string]$Blender = "C:\Program Files (x86)\Steam\steamapps\common\Blender\blender.exe"
)
$root = Split-Path $PSScriptRoot -Parent
if (-not (Test-Path $Blend)) { "Blend file not found: $Blend"; exit 1 }
if (-not (Test-Path $Blender)) { "Blender not found at $Blender (pass -Blender)"; exit 1 }
$cli = Join-Path $root "tools\blender\export_scene_cli.py"
& $Blender -b $Blend --python-exit-code 3 --python $cli -- $Out 2>&1 |
    ForEach-Object { "$_" } | Where-Object { $_ -match '^##|Error|Traceback' }
if ($LASTEXITCODE -ne 0) { "Export failed ($LASTEXITCODE)"; exit $LASTEXITCODE }
