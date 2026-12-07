# Installs and enables the LocoLab Map Editor (REX + MapLiveEdit) add-on in Blender 5.x.
# Usage: scripts\install-blender-addon.ps1 [-Blender <path\to\blender.exe>]
param(
    [string]$Blender = "C:\Program Files (x86)\Steam\steamapps\common\Blender\blender.exe"
)
$root = Split-Path $PSScriptRoot -Parent
$src = Join-Path $root "tools\blender\loco_map_editor"
if (-not (Test-Path $src)) { "Add-on source not found at $src"; exit 1 }
if (-not (Test-Path $Blender)) { "Blender not found at $Blender (pass -Blender)"; exit 1 }

# Query Blender's own user addons directory and install cleanly via Python.
$py = @"
import bpy, shutil, sys
from pathlib import Path
src = Path(r'$src')
addons_dir = Path(bpy.utils.user_resource('SCRIPTS', path='addons', create=True))
dst = addons_dir / 'loco_map_editor'
try:
    bpy.ops.preferences.addon_disable(module='loco_map_editor')
except Exception:
    pass
for k in [m for m in list(sys.modules) if m == 'loco_map_editor' or m.startswith('loco_map_editor.')]:
    del sys.modules[k]
if dst.exists():
    shutil.rmtree(dst)
shutil.copytree(src, dst)
bpy.ops.preferences.addon_refresh()
bpy.ops.preferences.addon_enable(module='loco_map_editor')
bpy.ops.wm.save_userpref()
print(f'## INSTALLED loco_map_editor -> {dst}', flush=True)
"@

& $Blender -b --python-exit-code 3 --python-expr $py 2>&1 |
    ForEach-Object { "$_" } | Where-Object { $_ -match '^##|Error|Traceback' }
if ($LASTEXITCODE -ne 0) { "Install failed ($LASTEXITCODE)"; exit $LASTEXITCODE }
