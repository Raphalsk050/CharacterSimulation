# Installs the LocoLab Map Editor add-on in Blender as a link to tools\blender\loco_map_editor, so
# edits in the repository reach Blender with "Reload Add-on" (LocoLab panel) and no copy goes stale.
# Usage: scripts\install-blender-addon.ps1 [-Blender <path\to\blender.exe>] [-Copy]
#   -Copy  copies the files instead of linking (a portable install that does not follow the repo)
param(
    [string]$Blender = "C:\Program Files (x86)\Steam\steamapps\common\Blender\blender.exe",
    [switch]$Copy
)
$root = Split-Path $PSScriptRoot -Parent
$src = Join-Path $root "tools\blender\loco_map_editor"
if (-not (Test-Path $src)) { "Add-on source not found at $src"; exit 1 }
if (-not (Test-Path $Blender)) { "Blender not found at $Blender (pass -Blender)"; exit 1 }
$mode = if ($Copy) { "copy" } else { "link" }

# Blender itself says where its user add-ons live; the link/copy is made from Python so the
# folder is right for whatever Blender version is installed.
$py = @"
import bpy, shutil, sys, os, subprocess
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
# A link is removed as a link (never rmtree through it: that would delete the repository's files).
if os.path.lexists(dst):
    if os.path.isjunction(dst):
        os.rmdir(dst)
    elif dst.is_symlink():
        os.unlink(dst)
    else:
        shutil.rmtree(dst)
if '$mode' == 'link':
    subprocess.run(['cmd', '/c', 'mklink', '/J', str(dst), str(src)], check=True, capture_output=True)
else:
    shutil.copytree(src, dst, ignore=shutil.ignore_patterns('__pycache__'))
bpy.ops.preferences.addon_refresh()
bpy.ops.preferences.addon_enable(module='loco_map_editor')
bpy.ops.wm.save_userpref()
print(f'## INSTALLED loco_map_editor ($mode) -> {dst}', flush=True)
"@

& $Blender -b --python-exit-code 3 --python-expr $py 2>&1 |
    ForEach-Object { "$_" } | Where-Object { $_ -match '^##|Error|Traceback' }
if ($LASTEXITCODE -ne 0) { "Install failed ($LASTEXITCODE)"; exit $LASTEXITCODE }
