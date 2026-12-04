# Bakes the level's light once and keeps it (cache\light_<key>.bin beside the program): the game
# then starts from the file, in every build, until the level, the sun or the bake's own version
# (kBakeVersion, world/LightBake.h) changes. Each quality has its own file.
#   scripts\bake.ps1                      # normal
#   scripts\bake.ps1 -Quality high        # draft | normal | high | ultra
#   scripts\bake.ps1 -Quality high -Force # again, though a file is kept
# The file is also copied to the test folder (-Test), so that folder never bakes.
param(
    [ValidateSet("draft", "normal", "high", "ultra")][string]$Quality = "normal",
    [switch]$Force,
    [string]$Config = "RelWithDebInfo",
    [string]$BuildDir = "C:\dev\_build\gta-loco",
    [string]$Test = "C:\dev\_build\gta-loco-teste"
)
$env:LOCO_BAKE_QUALITY = $Quality
# Switches are removed, never set to "": PowerShell 7.7 keeps an empty variable and the game sees it as set.
if ($Force) { $env:LOCO_BAKE_CACHE = "0" } else { Remove-Item env:LOCO_BAKE_CACHE -ErrorAction SilentlyContinue }
$env:LOCO_QUIT_AT = "0.5"
$env:LOCO_UI = "0"
Push-Location "$BuildDir\run"
try {
    $time = Measure-Command { $log = & "$BuildDir\$Config\loco_lab.exe" 2>&1 | ForEach-Object { "$_" } }
} finally {
    Pop-Location
    foreach ($v in "LOCO_BAKE_QUALITY", "LOCO_BAKE_CACHE", "LOCO_QUIT_AT", "LOCO_UI") { Remove-Item "env:$v" -ErrorAction SilentlyContinue }
}
$log | Where-Object { $_ -match '^## (bake|lightmap)' }
"{0:N1} s in all" -f $time.TotalSeconds
$kept = $log | Where-Object { $_ -match 'bake: (?:read from|kept in) (\S+\.bin)' } | Select-Object -Last 1
if ($kept -match '(cache\\light_[0-9a-f]+\.bin)') {
    $file = Join-Path "$BuildDir\run" $Matches[1]
    if ((Test-Path $file) -and (Test-Path $Test)) {
        New-Item -ItemType Directory -Force "$Test\cache" | Out-Null
        Copy-Item $file "$Test\cache\" -Force
        $rooms = $file -replace 'light_', 'rooms_'   # the rooms' pictures of themselves, kept beside it
        if (Test-Path $rooms) { Copy-Item $rooms "$Test\cache\" -Force }
        "copied to $Test\cache"
    }
}
