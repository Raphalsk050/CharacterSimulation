# Captures gallery stages with renderer diagnosis switches, one folder per variant.
#   scripts\shot.ps1 -Only caixote -Out C:\dev\_build\gta-loco\cap\box -Variants "normal=;normals=LOCO_RENDER_DEBUG:2"
param(
    [string]$Only = "",
    [string]$Out = "C:\dev\_build\gta-loco\cap\shot",
    [string]$Variants = "normal=",
    [int]$Scale = 1,
    [string]$Config = "RelWithDebInfo",
    [string]$BuildDir = "C:\dev\_build\gta-loco"
)
$names = "LOCO_RENDER_DEBUG", "LOCO_CSM", "LOCO_SSGI", "LOCO_POST"
foreach ($variant in $Variants.Split(";")) {
    $label, $sets = $variant.Split("=", 2)
    # Removed, never set to "": PowerShell 7.7 keeps an empty variable and the game sees it as set.
    foreach ($n in $names) { Remove-Item "env:$n" -ErrorAction SilentlyContinue }
    if ($sets) {
        foreach ($pair in $sets.Split(",")) {
            $k, $v = $pair.Split(":", 2)
            if ($v) { Set-Item "env:$k" $v } else { Remove-Item "env:$k" -ErrorAction SilentlyContinue }
        }
    }
    $dir = Join-Path $Out $label
    New-Item -ItemType Directory -Force $dir | Out-Null
    & "$PSScriptRoot\run.ps1" -NoBuild -Gallery -Only $Only -Scale $Scale -Capture $dir -Config $Config -BuildDir $BuildDir | Out-Null
    "$label -> $((Get-ChildItem $dir -Filter *.png).Count) png"
}
foreach ($n in $names) { Remove-Item "env:$n" -ErrorAction SilentlyContinue }
