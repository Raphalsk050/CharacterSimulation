# The white furnace by numbers: balls of albedo 1 in a sky of one even grey must show as that
# grey, no darker and no lighter. Prints each ball's brightness at its middle and near its rim
# as a share of the background's (1.00 is right). Top row: a dielectric; bottom row: a metal;
# roughness 1, 0.5, 0.1 from left to right (the camera looks from behind the row).
# The background each point is compared with lies as far from the picture's middle as the point
# does: the lens darkens the picture towards its corners, and that is not what is being measured.
#   scripts\furnace.ps1 [-Debug 7]     # -Debug: a debug view of the renderer (7 sky specular, 8 sky diffuse, 9 DFG)
param([string]$Out = "C:\dev\_build\gta-loco\cap\furnace", [string]$Debug = "")
# Removed, never set to "": PowerShell 7.7 keeps an empty variable and the game sees it as set.
if ($Debug) { $env:LOCO_RENDER_DEBUG = $Debug } else { Remove-Item env:LOCO_RENDER_DEBUG -ErrorAction SilentlyContinue }
& "$PSScriptRoot\scene.ps1" -Out $Out -Only "lab_furnace" -Scale 1 | Out-Null
Remove-Item env:LOCO_RENDER_DEBUG -ErrorAction SilentlyContinue
Add-Type -AssemblyName System.Drawing
$b = New-Object System.Drawing.Bitmap (Join-Path $Out "lab_furnace.png")
$cx = $b.Width / 2; $cy = $b.Height / 2
function Lum($x, $y) { $s = 0; for ($dy = -3; $dy -le 3; $dy++) { for ($dx = -3; $dx -le 3; $dx++) { $c = $b.GetPixel([int]$x + $dx, [int]$y + $dy); $s += ($c.R + $c.G + $c.B) / 3.0 } }; $s / 49.0 }
# The background at the same distance from the middle: on the row between the two rows of balls.
function Share($x, $y) { $r = [Math]::Sqrt(($x - $cx) * ($x - $cx) + ($y - $cy) * ($y - $cy)); $bx = if ($x -ge $cx) { $cx + $r } else { $cx - $r }; if ($r -lt 200) { $bx = $cx + $r }; (Lum $x $y) / (Lum ([Math]::Min($b.Width - 8, [Math]::Max(8, $bx))) $cy) }
$worst = 0.0
foreach ($row in @(@("dielectric", 300), @("metal", 600))) {
    $line = "{0,-11}" -f $row[0]; $i = 0
    foreach ($x in 460, 800, 1140) {
        $m = Share $x $row[1]; $r = Share ($x + 70) $row[1]
        $line += "  rough {0}: middle {1:N2} rim {2:N2}" -f @("1.0", "0.5", "0.1")[$i], $m, $r; $i++
        $worst = [Math]::Max($worst, [Math]::Max([Math]::Abs($m - 1), [Math]::Abs($r - 1)))
    }
    $line
}
"furthest from 1.00: {0:N2}" -f $worst
$b.Dispose()
