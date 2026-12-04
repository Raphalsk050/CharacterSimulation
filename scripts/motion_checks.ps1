# What the picture gets wrong only while the camera moves. The level stands still and the camera
# goes round a point of it; one frame is caught on the way and the game says where the camera was
# for it. Then the same view is drawn with the camera standing there. Nothing in the level moved:
# whatever the two pictures differ by is the error of something that leans on the last frame (the
# reflections of what is on the screen, the light bounced off it), which shows as reflections in
# the wrong place, doubled or dragged behind.
# For each scene: with everything on, without the screen's reflections, without its bounced light,
# without both (what is left then is the method's own error: the level's idle animation, grain).
#   scripts\motion_checks.ps1                 # every scene
#   scripts\motion_checks.ps1 -Only mirror -Keep
# The dust, the eye-like exposure and the night goggles are off: they change from run to run.
param([string]$Only = "", [string]$Out = "C:\dev\_build\gta-loco\cap\motion", [switch]$Keep, [string]$Config = "RelWithDebInfo", [string]$BuildDir = "C:\dev\_build\gta-loco")
$ErrorActionPreference = "Stop"
Add-Type -AssemblyName System.Drawing
if (-not ("MotionImg" -as [type])) {
    Add-Type -TypeDefinition @"
public static class MotionImg {
    static double Luma(byte[] p, int i) { return 0.0722 * p[i] + 0.7152 * p[i + 1] + 0.2126 * p[i + 2]; }
    // { share of the picture that differs by more than thr, mean difference, the largest block's (32 px) mean difference }
    public static double[] Diff(byte[] a, byte[] b, int w, int h, int stride, double thr) {
        long over = 0; double sum = 0; double worst = 0;
        for (int by = 0; by + 32 <= h; by += 32) for (int bx = 0; bx + 32 <= w; bx += 32) {
            double block = 0;
            for (int y = by; y < by + 32; ++y) for (int x = bx; x < bx + 32; ++x) {
                int i = y * stride + x * 4; double d = System.Math.Abs(Luma(a, i) - Luma(b, i));
                sum += d; block += d; if (d > thr) ++over;
            }
            worst = System.Math.Max(worst, block / 1024.0);
        }
        double n = (double)(w / 32 * 32) * (h / 32 * 32);
        return new double[] { over / n, sum / n, worst };
    }
    // The share of each of n upright strips of the picture that differs by more than thr.
    public static double[] Strips(byte[] a, byte[] b, int w, int h, int stride, double thr, int n) {
        double[] share = new double[n];
        for (int s = 0; s < n; ++s) {
            int x0 = w * s / n, x1 = w * (s + 1) / n; long over = 0;
            for (int y = 0; y < h; ++y) for (int x = x0; x < x1; ++x) {
                int i = y * stride + x * 4; if (System.Math.Abs(Luma(a, i) - Luma(b, i)) > thr) ++over;
            }
            share[s] = (double)over / ((double)(x1 - x0) * h);
        }
        return share;
    }
    // The mean brightness (0..255) of each of n upright strips of the picture, between two heights
    // of it (0 the top .. 1 the bottom).
    public static double[] StripMean(byte[] a, int w, int h, int stride, int n, double top, double bottom) {
        double[] mean = new double[n];
        int y0 = (int)(h * top), y1 = (int)(h * bottom);
        for (int s = 0; s < n; ++s) {
            int x0 = w * s / n, x1 = w * (s + 1) / n; double sum = 0;
            for (int y = y0; y < y1; ++y) for (int x = x0; x < x1; ++x) sum += Luma(a, y * stride + x * 4);
            mean[s] = sum / ((double)(x1 - x0) * (y1 - y0));
        }
        return mean;
    }
    // Holes in the outline of what one picture has and the other has not (a cloud cut in two by
    // something drawn over the middle of it). Column by column: the runs of pixels that differ by
    // more than thr, six pixels long at least (a thin line along a horizon is not the cloud); of
    // what lies between the first run's start and the last one's end, the share in no run.
    public static double Holes(byte[] a, byte[] b, int w, int h, int stride, double thr) {
        long inside = 0, holes = 0;
        for (int x = 0; x < w; ++x) {
            int first = -1, last = -1, changed = 0, run = 0;
            for (int y = 0; y <= h; ++y) {
                bool differs = false;
                if (y < h) { int i = y * stride + x * 4; differs = System.Math.Abs(Luma(a, i) - Luma(b, i)) > thr; }
                if (differs) { ++run; continue; }
                if (run >= 6) { if (first < 0) first = y - run; last = y - 1; changed += run; }
                run = 0;
            }
            if (first < 0) continue;
            inside += last - first + 1; holes += last - first + 1 - changed;
        }
        return inside > 0 ? (double)holes / inside : 0.0;
    }
}
"@
}
$exe = "$BuildDir\$Config\loco_lab.exe"
$vars = "LOCO_SMOKE_AT", "SE_CLOUD_SHADE_NEAR", "LOCO_UI", "LOCO_HUD", "LOCO_TELEPORT", "LOCO_CAMERA", "LOCO_CAPTURE", "LOCO_CAPTURE_TIMES", "LOCO_CAPTURE_SCALE", "LOCO_QUIT_AT", "LOCO_NIGHT_VISION", "LOCO_VSYNC", "LOCO_DUST",
        "LOCO_AUTOEXPOSURE", "LOCO_SSR", "LOCO_BOUNCE", "LOCO_CLOUDS", "LOCO_CLOUD_SHADE", "LOCO_LOD", "LOCO_LEVEL", "SE_CLOUD_THROUGH"
$script:shot = 0
function Shot([string]$marker, [string]$camera, [hashtable]$with) {
    # Removed, never set to "": PowerShell 7.7 keeps an empty variable and the game sees it as set.
    foreach ($v in $vars) { Remove-Item "env:$v" -ErrorAction SilentlyContinue }
    $dir = Join-Path $Out ("m{0:D2}" -f $script:shot); $script:shot++
    New-Item -ItemType Directory -Force $dir | Out-Null
    Get-ChildItem $dir -Filter *.png | Remove-Item -Force
    $env:LOCO_UI = "0"; $env:LOCO_HUD = "0"; $env:LOCO_DUST = "0"; $env:LOCO_AUTOEXPOSURE = "0"; $env:LOCO_NIGHT_VISION = "0"
    $env:LOCO_TELEPORT = $marker; $env:LOCO_CAMERA = $camera
    $env:LOCO_CAPTURE = "$dir\"; $env:LOCO_CAPTURE_TIMES = "3.0"; $env:LOCO_CAPTURE_SCALE = "2"; $env:LOCO_QUIT_AT = "3.4"
    foreach ($k in $with.Keys) { Set-Item "env:$k" $with[$k] }
    Push-Location "$BuildDir\run"
    try { $log = & $exe 2>&1 | ForEach-Object { "$_" } } finally { Pop-Location; foreach ($v in $vars) { Remove-Item "env:$v" -ErrorAction SilentlyContinue } }
    $png = Get-ChildItem $dir -Filter *.png | Select-Object -First 1
    if (-not $png) { throw "no picture ($marker, $camera)" }
    $pose = ($log | Where-Object { $_ -match '^## pose 0 (look:\S+)' } | Select-Object -Last 1)
    $pose = if ($pose -match '(look:\S+)') { $Matches[1] } else { "" }
    $bmp  = New-Object System.Drawing.Bitmap $png.FullName
    $rect = New-Object System.Drawing.Rectangle 0, 0, $bmp.Width, $bmp.Height
    $data = $bmp.LockBits($rect, [System.Drawing.Imaging.ImageLockMode]::ReadOnly, [System.Drawing.Imaging.PixelFormat]::Format32bppArgb)
    $bytes = New-Object byte[] ($data.Stride * $bmp.Height)
    [System.Runtime.InteropServices.Marshal]::Copy($data.Scan0, $bytes, 0, $bytes.Length)
    $bmp.UnlockBits($data)
    $shot = [pscustomobject]@{ Px = $bytes; W = $bmp.Width; H = $bmp.Height; Stride = $data.Stride; Pose = $pose; File = $png.FullName }
    $bmp.Dispose()
    $shot
}
$script:passed = 0; $script:failed = 0
function Check([string]$what, [double]$value, [double]$limit, [string]$unit = "") {
    $ok = $value -le $limit
    if ($ok) { $script:passed++ } else { $script:failed++ }
    "##   {0} {1,-72} {2,8:N2} {3} (want <= {4:N2})" -f $(if ($ok) { "ok  " } else { "FAIL" }), $what, $value, $unit, $limit
}
# name = marker ; the camera's orbit: centre x,y,z, radius, height over the centre, degrees a second, degrees at the start, sway
$scenes = [ordered]@{
    "spheres"   = @("pbr_spheres",  "orbit:-137.3,0.9,-300.0,3.0,0.7,22,-125,0.25")   # chrome and gold over pale steps, in the open
    "mirror"    = @("bake_mirror",  "orbit:-95.0,0.5,-339.8,1.7,1.3,24,200,0.2")      # a mirror floor under coloured things
    "emissive"  = @("pbr_emissive", "orbit:-117.0,1.2,-299.6,1.5,0.3,24,235,0.15")    # tubes of light in a dark room, a polished floor
    "apartment" = @("apartment",    "orbit:-135.5,30.9,4.2,1.6,0.75,24,160,0.15")     # polished stone, glass, lamps
}
foreach ($name in $scenes.Keys) {
    if ($Only -and $name -notmatch $Only) { continue }
    $marker, $orbit = $scenes[$name]
    "## --- $name"
    $rows = @(@("everything on", @{}), @("no reflections of the screen", @{ LOCO_SSR = "0" }), @("no bounced light", @{ LOCO_BOUNCE = "0" }),
              @("neither (the method's own error)", @{ LOCO_SSR = "0"; LOCO_BOUNCE = "0" }))
    $result = @{}
    foreach ($row in $rows) {
        $moving = Shot $marker $orbit $row[1]
        if (-not $moving.Pose) { throw "the game did not say where the camera was" }
        $still = Shot $marker $moving.Pose $row[1]
        $d = [MotionImg]::Diff($moving.Px, $still.Px, $moving.W, $moving.H, $moving.Stride, 10)
        $result[$row[0]] = $d
        "##        {0,-36} differs in {1,6:N2} % of the picture, by {2,5:N2} on average, {3,6:N1} in the worst block (of 255)" -f $row[0], ($d[0] * 100), $d[1], $d[2]
    }
    $base = $result["neither (the method's own error)"]; $all = $result["everything on"]
    Check "$name`: the method itself (nothing leaning on the last frame): differs" ($base[0] * 100) 1.0 "%"
    Check "$name`: moving, everything on: differs (over the method's own)" (($all[0] - $base[0]) * 100) 1.5 "%"
    Check "$name`: ... the worst block (over the method's own)" ($all[2] - $base[2]) 12.0
}
# The clouds (CloudPass): a bank of them seen from a camera going round it, against the same view
# standing still. They keep nothing from one frame to the next, so the two must be the same
# picture; and with the clouds off the picture must be another one (the bank is there to be seen).
if (-not $Only -or "clouds" -match $Only) {
    "## --- clouds"
    $orbit  = "orbit:263.0,14.0,181.0,75.0,6.0,24,200,2.0"
    $result = @{}
    $stills = @{}
    foreach ($row in @(@("clouds on", @{}), @("clouds off (the method's own error)", @{ LOCO_CLOUDS = "0" }))) {
        $moving = Shot "clouds" $orbit $row[1]
        if (-not $moving.Pose) { throw "the game did not say where the camera was" }
        $still = Shot "clouds" $moving.Pose $row[1]
        $d = [MotionImg]::Diff($moving.Px, $still.Px, $moving.W, $moving.H, $moving.Stride, 10)
        $result[$row[0]] = $d
        $stills[$row[0]] = $still
        "##        {0,-36} differs in {1,6:N2} % of the picture, by {2,5:N2} on average, {3,6:N1} in the worst block (of 255)" -f $row[0], ($d[0] * 100), $d[1], $d[2]
    }
    $base = $result["clouds off (the method's own error)"]; $on = $result["clouds on"]
    $a = $stills["clouds on"]; $b = $stills["clouds off (the method's own error)"]
    $seen = [MotionImg]::Diff($a.Px, $b.Px, $a.W, $a.H, $a.Stride, 10)
    Check "clouds: moving against standing still: differs (over the method's own)" (($on[0] - $base[0]) * 100) 1.5 "%"
    Check "clouds: ... the worst block (over the method's own)" ($on[2] - $base[2]) 12.0
    Check "clouds: the bank is in the picture (share of it that changes with the clouds off, negated)" (-$seen[0] * 100) -3.0 "%"
    # ... and in one piece: nothing drawn after it wipes out a part of it (the mist did, where the
    # sky was behind the cloud: the pass order). Read without the shade the cloud casts, which is
    # not the cloud.
    $noShade = Shot "clouds" $a.Pose @{ LOCO_CLOUD_SHADE = "0" }
    $holes   = [MotionImg]::Holes($noShade.Px, $b.Px, $a.W, $a.H, $a.Stride, 6)
    Check "clouds: holes inside the bank's outline" ($holes * 100) 15.0 "%"
    # The clouds shade the world: the city under its layer of cloud, with their shade and without.
    $pose   = "look:-60,70,-90,0,20,0"
    $shaded = Shot "city_cross" $pose @{ LOCO_LEVEL = "city" }
    $sunny  = Shot "city_cross" $pose @{ LOCO_LEVEL = "city"; LOCO_CLOUD_SHADE = "0" }
    $shade  = [MotionImg]::Diff($shaded.Px, $sunny.Px, $shaded.W, $shaded.H, $shaded.Stride, 6)
    "##        the city with the clouds' shade against without: differs in {0,6:N2} % of the picture" -f ($shade[0] * 100)
    Check "clouds: they shade the city (share of the picture that changes, negated)" (-$shade[0] * 100) -5.0 "%"
}
# What stands near the ground shades it too, under the sky's clouds as anywhere: a body of smoke
# in the city's park, seen from above, with the shade of the volumes (the second of the two maps:
# the layer's is kilometres across, with texels wider than the smoke) and without it.
if (-not $Only -or "shade" -match $Only) {
    "## --- the shade of smoke under the sky's clouds"
    $pose  = "look:-24,30,-56,-24,0,-30"
    $smoke = @{ LOCO_LEVEL = "city"; LOCO_SMOKE_AT = "-24,4,-30" }
    $with  = Shot "city_park" $pose $smoke
    $less  = Shot "city_park" $pose ($smoke + @{ SE_CLOUD_SHADE_NEAR = "0" })
    $none  = Shot "city_park" $pose ($smoke + @{ LOCO_CLOUD_SHADE = "0" })
    $near  = [MotionImg]::Diff($with.Px, $less.Px, $with.W, $with.H, $with.Stride, 6)
    $all   = [MotionImg]::Diff($with.Px, $none.Px, $with.W, $with.H, $with.Stride, 6)
    "##        the smoke's own shade: differs in {0,6:N2} % of the picture, by {1,5:N2} on average; all the shade: {2,6:N2} %" -f ($near[0] * 100), $near[1], ($all[0] * 100)
    Check "shade: smoke under the sky's clouds darkens the ground (share of the picture, negated)" (-$near[0] * 100) -1.0 "%"
    # Seen from an eye that moves, it is where it was: the map is laid in whole texels.
    $moving = Shot "city_park" "orbit:-24,0,-30,38,26,24,200,0.25" $smoke
    if ($moving.Pose) {
        $still = Shot "city_park" $moving.Pose $smoke
        $d     = [MotionImg]::Diff($moving.Px, $still.Px, $moving.W, $moving.H, $moving.Stride, 10)
        "##        moving against standing still: differs in {0,6:N2} % of the picture, {1,6:N1} in the worst block" -f ($d[0] * 100), $d[2]
        Check "shade: the smoke's shade, eye moving against standing still: differs" ($d[0] * 100) 1.5 "%"
    }
}
# The row of banks, thin to thick (marker cloud_row): seen square on, each bank in its own fifth
# of the picture, the thinnest to the right. The thicker the bank, the more of its fifth it hides.
if (-not $Only -or "row" -match $Only) {
    "## --- clouds, thin to thick"
    # (The picture is what comes through the clouds, SE_CLOUD_THROUGH: white where nothing is hidden.
    # Each fifth's band of banks is read against the clear band over it: the lens darkens the
    # picture's corners, and that is not cloud.)
    $pose = "look:115,9,122,115,7,201"
    $t    = Shot "cloud_row" $pose @{ SE_CLOUD_THROUGH = "1" }
    $band = [MotionImg]::StripMean($t.Px, $t.W, $t.H, $t.Stride, 5, 0.30, 0.60)
    $sky  = [MotionImg]::StripMean($t.Px, $t.W, $t.H, $t.Stride, 5, 0.04, 0.16)
    $m    = 0..4 | ForEach-Object { 100.0 * $band[$_] / [Math]::Max($sky[$_], 1.0) }
    "##        what comes through each fifth, thickest bank first: {0:N1} {1:N1} {2:N1} {3:N1} {4:N1} % of the clear sky over it" -f $m[0], $m[1], $m[2], $m[3], $m[4]
    $worst = 0.0
    for ($i = 1; $i -lt 5; $i++) { $worst = [Math]::Max($worst, $m[$i - 1] - $m[$i]) }
    Check "row of banks: more comes through a thicker bank than through the thinner one beside it (by, at most)" $worst 0.5 "%"
    Check "row of banks: what comes through the thickest, of what comes through the thinnest" ($m[0] / [Math]::Max($m[4], 1.0)) 0.9
    Check "row of banks: the thinnest is a haze (what it hides)" (100.0 - $m[4]) 3.0 "%"
}
# Levels of detail (engine MeshLod): the city's cars drawn at the level chosen for their distance
# against the same cars at full detail. What is chosen is under a pixel off: the same picture.
if (-not $Only -or "lod" -match $Only) {
    "## --- levels of detail"
    $pose = "look:-3,1.7,-20,0,3,10"
    $with = Shot "city_cross" $pose @{ LOCO_LEVEL = "city"; LOCO_CLOUDS = "0" }
    $full = Shot "city_cross" $pose @{ LOCO_LEVEL = "city"; LOCO_CLOUDS = "0"; LOCO_LOD = "0" }
    $d = [MotionImg]::Diff($with.Px, $full.Px, $with.W, $with.H, $with.Stride, 10)
    "##        cars at their levels against full detail: differs in {0,6:N3} % of the picture, {1,6:N1} in the worst block" -f ($d[0] * 100), $d[2]
    Check "levels of detail: differs from full detail" ($d[0] * 100) 0.3 "%"
    Check "levels of detail: ... the worst block" $d[2] 8.0
}
"## ==== motion checks: {0} passed, {1} failed" -f $script:passed, $script:failed
if (-not $Keep) { Remove-Item $Out -Recurse -Force -ErrorAction SilentlyContinue }
if ($script:failed -gt 0) { exit 1 }
