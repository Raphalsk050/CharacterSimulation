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
    [string]$AnimSet = ""     # another animation set, e.g. animsets/ual.json (the default is animsets/uefn.json)
)
if (-not $NoBuild) {
    & "$PSScriptRoot\build.ps1" -Config $Config -Target loco_lab -BuildDir $BuildDir
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
}
if ($Showcase -or $Gallery -or $WeaponGallery -or $Tour) { $Demo = $true }
$env:LOCO_DEMO = if ($WeaponGallery) { "5" } elseif ($Tour) { "4" } elseif ($Gallery) { "3" } elseif ($Showcase) { "2" } elseif ($Demo) { "1" } else { "" }
$env:LOCO_CAMERA = $Camera
$env:LOCO_STATS = if ($Demo -or $Seconds -gt 0) { "1" } else { "" }
$env:LOCO_QUIT_AT = if ($Seconds -gt 0) { "$Seconds" } else { "" }
$env:LOCO_TELEPORT = $Teleport
$env:LOCO_VSYNC = if ($NoVSync) { "0" } else { "" }
$env:LOCO_UI = if ($Demo -or $NoUi) { "0" } else { "" }
$env:LOCO_CAPTURE = $Capture
$env:LOCO_CAPTURE_TIMES = $CaptureTimes
$env:LOCO_CAPTURE_SCALE = if ($Scale -gt 0) { "$Scale" } elseif ($WeaponGallery) { "1" } elseif ($Gallery) { "2" } elseif ($Capture) { "4" } else { "" }  # thumbnails
$env:LOCO_GALLERY_ONLY = $Only
$env:LOCO_PREVIEW = $Preview
$env:LOCO_ANIMSET = $AnimSet
$env:LOCO_RECORD = $Record
$env:LOCO_TOUR = $Segments
$env:LOCO_RECORD_KBPS = if ($Kbps -gt 0) { "$Kbps" } else { "" }
if ($Record) { $env:LOCO_VSYNC = "0" }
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
