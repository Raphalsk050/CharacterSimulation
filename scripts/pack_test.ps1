# Packs the test build into a zip that runs on another computer: the exe and the DLLs it needs, the
# engine's assets, and only the game files the animation set loads (not the 2.3 GB of packs).
#
#   pwsh scripts\pack_test.ps1                   # C:\dev\_build\gta-loco-teste -> gta_teste_<date>.zip beside it
#   pwsh scripts\pack_test.ps1 -Natureza         # with the plants and ground maps (C:\dev\_assets\nature, ~1 GB)
#   pwsh scripts\pack_test.ps1 -Antigas          # with the old animation set too (jogar_animacoes_antigas.bat)
#   pwsh scripts\pack_test.ps1 -Cache            # with the baked light and mesh caches (no bake on the first run)
#
# On the other computer: unzip anywhere, run jogar.bat. The game finds its files through
# LOCO_ASSETS_DIR (and LOCO_NATURE_DIR), set by the .bat.
param(
    [string]$Build = "C:\dev\_build\gta-loco-teste",
    [string]$Out = "",
    [switch]$Natureza,
    [switch]$Antigas,
    [switch]$Cache,
    [string]$NatureDir = "C:\dev\_assets\nature"
)
$ErrorActionPreference = "Stop"
$root   = Split-Path -Parent $PSScriptRoot
$assets = Join-Path $root "assets"
if (-not $Out) { $Out = Join-Path $Build ("gta_teste_" + (Get-Date -Format "yyyy-MM-dd_HHmm") + ".zip") }
$stage = Join-Path ([System.IO.Path]::GetTempPath()) "gta_teste_pack"
if (Test-Path $stage) { Remove-Item -Recurse -Force $stage }
New-Item -ItemType Directory -Force $stage | Out-Null
$data = Join-Path $stage "dados"

function Copy-Into([string]$from, [string]$to) {
    New-Item -ItemType Directory -Force (Split-Path -Parent $to) | Out-Null
    Copy-Item -LiteralPath $from -Destination $to -Force
}

# The exe and what it links to (the C++ runtime copied beside it: no installer on the other side).
foreach ($f in "loco_lab.exe", "OpenAL32.dll") {
    $src = Join-Path $Build $f
    if (-not (Test-Path $src)) { throw "missing $src" }
    Copy-Item $src $stage
}
foreach ($f in "msvcp140.dll", "vcruntime140.dll", "vcruntime140_1.dll") { Copy-Item (Join-Path $env:WINDIR "System32\$f") $stage }

# The engine's assets (shaders, fonts, textures, config), as the build copied them.
Copy-Item -Recurse (Join-Path $Build "assets") (Join-Path $stage "assets")
if ($Cache -and (Test-Path (Join-Path $Build "cache"))) { Copy-Item -Recurse (Join-Path $Build "cache") (Join-Path $stage "cache") }

# The game's assets, all but the packs.
$gameAssets = Join-Path $data "assets"
New-Item -ItemType Directory -Force $gameAssets | Out-Null
Get-ChildItem $assets -Force | Where-Object { $_.Name -ne "packs" } | ForEach-Object { Copy-Item -Recurse $_.FullName (Join-Path $gameAssets $_.Name) }

# From the packs and the new pack's folder, only the files the animation sets name.
function Get-Files($node, [System.Collections.Generic.HashSet[string]]$into) {
    if ($null -eq $node) { return }
    if ($node -is [string]) {
        if ($node -match '\.(fbx|glb|gltf|bvh)$') { [void]$into.Add($node) }
        return
    }
    if ($node -is [System.Collections.IEnumerable] -and $node -isnot [System.Collections.IDictionary]) {
        foreach ($x in $node) { Get-Files $x $into }
        return
    }
    foreach ($p in $node.PSObject.Properties) { Get-Files $p.Value $into }
}
$sets = @("animsets/novo.json")
if ($Antigas) { $sets += "animsets/uefn.json" }
$files = [System.Collections.Generic.HashSet[string]]::new()
foreach ($s in $sets) {
    $text = (Get-Content (Join-Path $assets $s) -Raw) -split "`n" | Where-Object { $_ -notmatch '^\s*//' }
    Get-Files (($text -join "`n") | ConvertFrom-Json) $files
}
$missing = 0
foreach ($rel in $files) {
    if ([System.IO.Path]::IsPathRooted($rel)) { Write-Warning "absolute path left out: $rel"; continue }
    $src = [System.IO.Path]::GetFullPath((Join-Path $assets $rel))
    $dst = [System.IO.Path]::GetFullPath((Join-Path $gameAssets $rel))
    if (-not $dst.StartsWith($data)) { Write-Warning "outside the package, left out: $rel"; continue }
    if (-not (Test-Path -LiteralPath $src)) { Write-Warning "missing: $src"; $missing++; continue }
    if ($rel -like "*.gltf") {
        # A .gltf names its buffers and textures beside it: the whole folder.
        $dir = Split-Path -Parent $dst
        if (-not (Test-Path $dir)) { Copy-Item -Recurse (Split-Path -Parent $src) $dir }
    } elseif (-not (Test-Path -LiteralPath $dst)) {
        Copy-Into $src $dst
    }
}

if ($Natureza) {
    if (-not (Test-Path $NatureDir)) { throw "missing $NatureDir" }
    Copy-Item -Recurse $NatureDir (Join-Path $data "nature")
}

# The launchers.
$common = @"
@echo off
cd /d "%~dp0"
set LOCO_ASSETS_DIR=%~dp0dados\assets
if exist "%~dp0dados\nature" set LOCO_NATURE_DIR=%~dp0dados\nature
set LOCO_TELEPORT=
"@
Set-Content -Encoding ascii (Join-Path $stage "jogar.bat") ($common + "`r`nstart `"`" loco_lab.exe`r`n")
if ($Antigas) {
    Set-Content -Encoding ascii (Join-Path $stage "jogar_animacoes_antigas.bat") ($common + "`r`nset LOCO_ANIMSET=animsets/uefn.json`r`nstart `"`" loco_lab.exe`r`n")
}

# The zip (Windows' own tar writes zip, and quicker than Compress-Archive).
if (Test-Path $Out) { Remove-Item -Force $Out }
New-Item -ItemType Directory -Force (Split-Path -Parent $Out) | Out-Null
& tar.exe -a -c -f $Out -C $stage .
if ($LASTEXITCODE -ne 0) { throw "tar failed ($LASTEXITCODE)" }
$mb = [math]::Round((Get-Item $Out).Length / 1MB)
$n  = (Get-ChildItem -Recurse -File $stage).Count
Remove-Item -Recurse -Force $stage
Write-Host ""
Write-Host "Pronto: $Out  ($mb MB, $n arquivos, $($files.Count) animacoes)"
if ($missing -gt 0) { Write-Host "Faltaram $missing arquivos (avisos acima)." }
Write-Host "No outro PC: descompactar em qualquer pasta e rodar jogar.bat."
