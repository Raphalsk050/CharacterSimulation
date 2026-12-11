# Packs the test build into a zip that runs on another computer: the exe and the DLLs it needs, the
# engine's assets, and only the game files the animation set loads (not the 2.3 GB of packs).
#
#   pwsh scripts\pack_test.ps1                   # C:\dev\_build\gta-loco-teste -> gta_teste_<date>.zip beside it
#   pwsh scripts\pack_test.ps1 -Natureza         # with the plants and ground maps (C:\dev\_assets\nature, ~1 GB)
#   pwsh scripts\pack_test.ps1 -Antigas          # with the old animation set too (jogar_animacoes_antigas.bat)
#   pwsh scripts\pack_test.ps1 -Cache            # with the baked light and mesh caches (no bake on the first run)
#   pwsh scripts\pack_test.ps1 -Tudo             # all of the above, every animation set of the menu, and the
#                                                # menu itself (the test folder's jogar.bat, pointed at the zip)
#
# On the other computer: unzip anywhere, run jogar.bat. The game finds its files through
# LOCO_ASSETS_DIR (and LOCO_NATURE_DIR), set by the .bat.
param(
    [string]$Build = "C:\dev\_build\gta-loco-teste",
    [string]$Out = "",
    [switch]$Natureza,
    [switch]$Antigas,
    [switch]$Cache,
    [switch]$Tudo,
    [string]$NatureDir = "C:\dev\_assets\nature"
)
$ErrorActionPreference = "Stop"
if ($Tudo) { $Natureza = $true; $Antigas = $true; $Cache = $true }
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

# The game's assets, all but the packs and the raw source packs (assets/source, 13 GB).
$gameAssets = Join-Path $data "assets"
New-Item -ItemType Directory -Force $gameAssets | Out-Null
Get-ChildItem $assets -Force | Where-Object { $_.Name -notin "packs", "source" } | ForEach-Object { Copy-Item -Recurse $_.FullName (Join-Path $gameAssets $_.Name) }

# From the packs and assets/source, only the files the animation sets name (with the sets they include).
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
$sets = [System.Collections.Generic.List[string]]::new()
$sets.Add("animsets/novo.json")
if ($Antigas) { $sets.Add("animsets/uefn.json") }
if ($Tudo) { foreach ($s in "animsets/uefn_walk_novo.json", "animsets/novo_corpos.json") { $sets.Add($s) } }
$files = [System.Collections.Generic.HashSet[string]]::new()
$read = [System.Collections.Generic.HashSet[string]]::new()
for ($i = 0; $i -lt $sets.Count; $i++) {
    $s = $sets[$i]
    if (-not $read.Add($s)) { continue }
    $text = (Get-Content (Join-Path $assets $s) -Raw) -split "`n" | Where-Object { $_ -notmatch '^\s*//' }
    $json = ($text -join "`n") | ConvertFrom-Json
    Get-Files $json $files
    # "include" names other sets beside this one (novo.json includes cover.json).
    foreach ($inc in @($json.include)) { if ($inc) { $sets.Add((Split-Path -Parent $s) + "/" + $inc) } }
}
Write-Host "Sets: $($read -join ', ')"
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

# The launchers. The exe finds dados\ beside itself (main.cpp): no paths here, and opening
# loco_lab.exe directly works as well.
$common = @"
@echo off
cd /d "%~dp0"
set LOCO_TELEPORT=
"@
$menu = Join-Path $Build "jogar.bat"
if ($Tudo -and (Test-Path $menu)) {
    # The test folder's menu, reading the zip's files; without the options that need this computer
    # (u = the build in progress, a = the old exes).
    $menuLines = [System.Collections.Generic.List[string]]::new()
    $skip = $false
    foreach ($line in Get-Content $menu) {
        if ($line -match '^:(antiga|andamento)\s*$') { $skip = $true; continue }
        if ($line -match '^:jogo\s*$') { $skip = $false }
        if ($skip) { continue }
        if ($line -match 'goto (antiga|andamento)\s*$' -or $line -cmatch '^echo\s+[ua]\s{2}') { continue }
        if ($line -match '^rem Os arquivos do jogo vem do projeto') { $menuLines.Add('rem O jogo acha os arquivos em dados\, ao lado do exe.'); continue }
        if ($line -match '^set "LOCO_ASSETS_DIR=') { $menuLines.Add('set "LOCO_ASSETS_DIR="'); $menuLines.Add('set "LOCO_NATURE_DIR="'); continue }
        $menuLines.Add($line)
    }
    Set-Content -Encoding ascii (Join-Path $stage "jogar.bat") (($menuLines -join "`r`n") + "`r`n") -NoNewline
} else {
    Set-Content -Encoding ascii (Join-Path $stage "jogar.bat") ($common + "`r`nstart `"`" loco_lab.exe`r`n")
}
if ($Antigas -and -not $Tudo) {
    Set-Content -Encoding ascii (Join-Path $stage "jogar_animacoes_antigas.bat") ($common + "`r`nset LOCO_ANIMSET=animsets/uefn.json`r`nstart `"`" loco_lab.exe`r`n")
}

# The zip (Windows' own tar writes zip, and quicker than Compress-Archive).
if (Test-Path $Out) { Remove-Item -Force $Out }
New-Item -ItemType Directory -Force (Split-Path -Parent $Out) | Out-Null
# Entries named as they are (dados/..., not ./dados/...).
$names = @(Get-ChildItem -Force $stage | ForEach-Object Name)
& tar.exe -a -c -f $Out -C $stage @names
if ($LASTEXITCODE -ne 0) { throw "tar failed ($LASTEXITCODE)" }
$mb = [math]::Round((Get-Item $Out).Length / 1MB)
$n  = (Get-ChildItem -Recurse -File $stage).Count
Remove-Item -Recurse -Force $stage
Write-Host ""
Write-Host "Pronto: $Out  ($mb MB, $n arquivos, $($files.Count) animacoes)"
if ($missing -gt 0) { Write-Host "Faltaram $missing arquivos (avisos acima)." }
Write-Host "No outro PC: descompactar em qualquer pasta e rodar jogar.bat (ou loco_lab.exe direto)."
