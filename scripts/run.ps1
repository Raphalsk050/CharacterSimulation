# Builds (unless -NoBuild) and runs Locomotion Lab.
#   scripts\run.ps1                         play
#   scripts\run.ps1 -Demo -Seconds 20       unattended tour that prints frame/image statistics
param(
    [switch]$NoBuild,
    [switch]$Demo,
    [switch]$Showcase,
    [switch]$Gallery,
    [switch]$WeaponGallery,   # every weapon model from the side, three-quarters and in the hand (-Only pistol,smg)
    [switch]$Tour,            # scripted, captioned walk through every variant
    [string]$Record = "",     # .mp4 to write (H.264, Windows' own encoder); the run is stepped frame by frame
    [string]$Segments = "",   # tour: "a-b", segments counted from 0
    [int]$Kbps = 0,
    [string]$Preview = "",    # animset slot to play alone on the player (the clip as converted)
    [string]$Camera = "",
    [float]$Seconds = 0,
    [string]$Teleport = "",
    [string]$Config = "RelWithDebInfo",
    [string]$BuildDir = "C:\dev\_build\gta-loco",
    [switch]$NoVSync,
    [string]$Capture = "",
    [string]$CaptureTimes = "",
    [string]$Only = "",       # gallery: only the stages whose name contains one of these (comma separated)
    [int]$Scale = 0,          # capture downscale (1 = full size)
    [switch]$NoUi,            # hide the debug panels
    [string]$AnimSet = ""     # another animation set, e.g. animsets/uefn.json (the default is animsets/novo.json)
)
if (-not $NoBuild) {
    & "$PSScriptRoot\build.ps1" -Config $Config -Target loco_lab -BuildDir $BuildDir
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
}
if ($Showcase -or $Gallery -or $WeaponGallery -or $Tour) { $Demo = $true }
# An empty value removes the switch: PowerShell 7.7 keeps a variable set to "", and the game then
# sees it as set (LOCO_STATS printed the nature lines in every run, some switches read "" as 0).
function Set-Switch([string]$name, [string]$value) {
    if ($value) { Set-Item "env:$name" $value } else { Remove-Item "env:$name" -ErrorAction SilentlyContinue }
}
Set-Switch LOCO_DEMO $(if ($WeaponGallery) { "5" } elseif ($Tour) { "4" } elseif ($Gallery) { "3" } elseif ($Showcase) { "2" } elseif ($Demo) { "1" } else { "" })
Set-Switch LOCO_CAMERA $Camera
Set-Switch LOCO_STATS $(if ($Demo -or $Seconds -gt 0) { "1" } else { "" })
Set-Switch LOCO_QUIT_AT $(if ($Seconds -gt 0) { "$Seconds" } else { "" })
Set-Switch LOCO_TELEPORT $Teleport
Set-Switch LOCO_VSYNC $(if ($NoVSync -or $Record) { "0" } else { "" })
Set-Switch LOCO_UI $(if ($Demo -or $NoUi) { "0" } else { "" })
Set-Switch LOCO_CAPTURE $Capture
Set-Switch LOCO_CAPTURE_TIMES $CaptureTimes
Set-Switch LOCO_CAPTURE_SCALE $(if ($Scale -gt 0) { "$Scale" } elseif ($WeaponGallery) { "1" } elseif ($Gallery) { "2" } elseif ($Capture) { "4" } else { "" })  # thumbnails
Set-Switch LOCO_GALLERY_ONLY $Only
Set-Switch LOCO_PREVIEW $Preview
Set-Switch LOCO_ANIMSET $AnimSet
Set-Switch LOCO_RECORD $Record
Set-Switch LOCO_TOUR $Segments
Set-Switch LOCO_RECORD_KBPS $(if ($Kbps -gt 0) { "$Kbps" } else { "" })
Push-Location "$BuildDir\run"
try {
    if ($Demo -or $Seconds -gt 0) {
        $out = & "$BuildDir\$Config\loco_lab.exe" 2>&1
        $code = $LASTEXITCODE
        $out | ForEach-Object { "$_" } | Where-Object { $_ -match '^##|\[error\]|\[critical\]|ERROR' } | Select-Object -First 60
        "EXIT $code"
    } else {
        & "$BuildDir\$Config\loco_lab.exe"
    }
} finally { Pop-Location }
