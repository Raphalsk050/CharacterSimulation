# What the renderer's features do to the picture, by numbers: each is drawn with and without (its
# LOCO_* switch), from a fixed view, and the two pictures are compared where the feature should
# show and where it must not. Says "ok" or "FAIL" for each check, what each feature costs in
# frame time, and ends with the count (exit code 1 if anything failed).
# The dust, the eye-like exposure and the night goggles are off for every picture: they change
# from run to run.
#   scripts\render_checks.ps1                  # all of them (about four minutes)
#   scripts\render_checks.ps1 -Only "dof|sky"  # the checks whose name matches
#   scripts\render_checks.ps1 -Keep            # keeps the pictures (in -Out) to look at
# Checked without pictures, in loco_tests: render_clusters, marks_from_shots, vehicle_skid_marks,
# light_bake (the sky worked out from the air).
param([string]$Only = "", [string]$Out = "C:\dev\_build\gta-loco\cap\checks", [switch]$Keep, [string]$BuildDir = "C:\dev\_build\gta-loco")

$ErrorActionPreference = "Stop"  # a check that cannot be worked out is not a check passed
Add-Type -AssemblyName System.Drawing
Add-Type -TypeDefinition @"
public static class Img {
    // A picture as 32-bit BGRA rows. Regions are shares of it: x0, y0 (top left) to x1, y1.
    static double Luma(byte[] p, int i) { return 0.0722 * p[i] + 0.7152 * p[i + 1] + 0.2126 * p[i + 2]; }
    // { share darker in a than in b by more than thr, share brighter, mean of a, mean of b } (0..255).
    public static double[] Diff(byte[] a, byte[] b, int w, int h, int stride, double x0, double y0, double x1, double y1, double thr) {
        long darker = 0, brighter = 0, n = 0; double ma = 0, mb = 0;
        for (int y = (int)(y0 * h); y < (int)(y1 * h); ++y) for (int x = (int)(x0 * w); x < (int)(x1 * w); ++x) {
            int i = y * stride + x * 4; double la = Luma(a, i), lb = Luma(b, i);
            ma += la; mb += lb; ++n;
            if (la < lb - thr) ++darker; else if (la > lb + thr) ++brighter;
        }
        if (n == 0) n = 1;
        return new double[] { (double)darker / n, (double)brighter / n, ma / n, mb / n };
    }
    // How sharp: the mean step in brightness from a pixel to the next (across only, or both ways).
    public static double Sharp(byte[] a, int w, int h, int stride, double x0, double y0, double x1, double y1, bool acrossOnly) {
        double s = 0; long n = 0;
        for (int y = (int)(y0 * h); y < (int)(y1 * h) - 1; ++y) for (int x = (int)(x0 * w); x < (int)(x1 * w) - 1; ++x) {
            int i = y * stride + x * 4; double l = Luma(a, i);
            s += System.Math.Abs(Luma(a, i + 4) - l); if (!acrossOnly) s += System.Math.Abs(Luma(a, i + stride) - l); ++n;
        }
        return n > 0 ? s / n : 0;
    }
    // The share of a region's pixels of a kind: 0 white (foam: every channel over 120, nearly
    // grey; the sea round it is under 70), 1 the tan of a wooden crate (red over green, well over
    // blue; the sea's red is the least of its three), 2 lit (brightness over 15: a layer drawn
    // alone in white, over the black of the rest and the mist's 5 or so on it).
    public static double Share(byte[] a, int w, int h, int stride, double x0, double y0, double x1, double y1, int kind) {
        long hit = 0, n = 0;
        for (int y = (int)(y0 * h); y < (int)(y1 * h); ++y) for (int x = (int)(x0 * w); x < (int)(x1 * w); ++x) {
            int i = y * stride + x * 4; int b = a[i], g = a[i + 1], r = a[i + 2]; ++n;
            int lo = System.Math.Min(r, System.Math.Min(g, b)), hi = System.Math.Max(r, System.Math.Max(g, b));
            if (kind == 0 && lo > 120 && hi - lo < 70) ++hit;
            if (kind == 1 && r > g && r > b + 35) ++hit;
            if (kind == 2 && Luma(a, i) > 15) ++hit;
        }
        return n > 0 ? (double)hit / n : 0;
    }
    // { red, green, blue, brightness } means.
    public static double[] Mean(byte[] a, int w, int h, int stride, double x0, double y0, double x1, double y1) {
        double r = 0, g = 0, b = 0; long n = 0;
        for (int y = (int)(y0 * h); y < (int)(y1 * h); ++y) for (int x = (int)(x0 * w); x < (int)(x1 * w); ++x) {
            int i = y * stride + x * 4; b += a[i]; g += a[i + 1]; r += a[i + 2]; ++n;
        }
        if (n == 0) n = 1;
        return new double[] { r / n, g / n, b / n, (0.2126 * r + 0.7152 * g + 0.0722 * b) / n };
    }
    // Where one material meets another, against inside each: rules is the same view drawn with
    // each layer in a flat colour (a step of more than 40 in any colour there: an edge between
    // layers; under 3: inside one). { mean step in a's brightness at the edges, inside, edge pixels }.
    public static double[] Seams(byte[] a, byte[] rules, int w, int h, int stride, double x0, double y0, double x1, double y1) {
        double se = 0, si = 0; long ne = 0, ni = 0;
        for (int y = (int)(y0 * h); y < (int)(y1 * h) - 1; ++y) for (int x = (int)(x0 * w); x < (int)(x1 * w) - 1; ++x) {
            int i = y * stride + x * 4, edge = 0;
            for (int c = 0; c < 3; ++c) edge = System.Math.Max(edge, System.Math.Max(System.Math.Abs(rules[i + c] - rules[i + 4 + c]), System.Math.Abs(rules[i + c] - rules[i + stride + c])));
            double step = System.Math.Abs(Luma(a, i + 4) - Luma(a, i)) + System.Math.Abs(Luma(a, i + stride) - Luma(a, i));
            if (edge > 40) { se += step; ++ne; } else if (edge < 3) { si += step; ++ni; }
        }
        return new double[] { ne > 0 ? se / ne : 0, ni > 0 ? si / ni : 0, ne };
    }
    // The mean step in brightness from one picture to the next, pixel by pixel (0..255).
    public static double Flicker(byte[] a, byte[] b, int w, int h, int stride, double x0, double y0, double x1, double y1) {
        double s = 0; long n = 0;
        for (int y = (int)(y0 * h); y < (int)(y1 * h); ++y) for (int x = (int)(x0 * w); x < (int)(x1 * w); ++x) {
            int i = y * stride + x * 4; s += System.Math.Abs(Luma(a, i) - Luma(b, i)); ++n;
        }
        return n > 0 ? s / n : 0;
    }
    // Round the blue mannequin (blue over red by 40, over 110; specks of sky taken out by an opening):
    // { mean brightness 2..5 px out from it, 9..20 px out, its pixels }. A dark trail round it: the
    // first under the second by more than in the same view drawn without what trails.
    public static double[] Rim(byte[] a, int w, int h, int stride, double x0, double y0, double x1, double y1) {
        int ax = (int)(x0 * w), ay = (int)(y0 * h), bw = (int)(x1 * w) - ax, bh = (int)(y1 * h) - ay;
        bool[] m = new bool[bw * bh], e = new bool[bw * bh];
        for (int y = 0; y < bh; ++y) for (int x = 0; x < bw; ++x) {
            int i = (ay + y) * stride + (ax + x) * 4; m[y * bw + x] = a[i] > a[i + 2] + 40 && a[i] > 110;
        }
        for (int y = 1; y < bh - 1; ++y) for (int x = 1; x < bw - 1; ++x) {
            bool all = true;
            for (int dy = -1; dy <= 1 && all; ++dy) for (int dx = -1; dx <= 1; ++dx) if (!m[(y + dy) * bw + x + dx]) { all = false; break; }
            e[y * bw + x] = all;
        }
        // Distance from the opened shape, counted in steps to any of the 8 neighbours (two passes).
        int[] d = new int[bw * bh]; long count = 0;
        for (int k = 0; k < d.Length; ++k) d[k] = 1000000;
        for (int y = 1; y < bh - 1; ++y) for (int x = 1; x < bw - 1; ++x) {
            bool on = false;
            for (int dy = -1; dy <= 1 && !on; ++dy) for (int dx = -1; dx <= 1; ++dx) if (e[(y + dy) * bw + x + dx]) { on = true; break; }
            if (on) { d[y * bw + x] = 0; ++count; }
        }
        for (int y = 0; y < bh; ++y) for (int x = 0; x < bw; ++x) {
            int k = y * bw + x, v = d[k];
            if (x > 0) v = System.Math.Min(v, d[k - 1] + 1);
            if (y > 0) { v = System.Math.Min(v, d[k - bw] + 1); if (x > 0) v = System.Math.Min(v, d[k - bw - 1] + 1); if (x < bw - 1) v = System.Math.Min(v, d[k - bw + 1] + 1); }
            d[k] = v;
        }
        for (int y = bh - 1; y >= 0; --y) for (int x = bw - 1; x >= 0; --x) {
            int k = y * bw + x, v = d[k];
            if (x < bw - 1) v = System.Math.Min(v, d[k + 1] + 1);
            if (y < bh - 1) { v = System.Math.Min(v, d[k + bw] + 1); if (x < bw - 1) v = System.Math.Min(v, d[k + bw + 1] + 1); if (x > 0) v = System.Math.Min(v, d[k + bw - 1] + 1); }
            d[k] = v;
        }
        double near = 0, far = 0; long nn = 0, nf = 0;
        for (int y = 0; y < bh; ++y) for (int x = 0; x < bw; ++x) {
            int v = d[y * bw + x], i = (ay + y) * stride + (ax + x) * 4;
            if (v >= 2 && v <= 5) { near += Luma(a, i); ++nn; } else if (v >= 9 && v <= 20) { far += Luma(a, i); ++nf; }
        }
        return new double[] { nn > 0 ? near / nn : 0, nf > 0 ? far / nf : 0, count };
    }
}
"@

$script:passed = 0; $script:failed = 0; $script:shots = @{}
$all = "LOCO_DUST", "LOCO_AUTOEXPOSURE", "LOCO_CONTACT", "LOCO_BOUNCE", "LOCO_SSGI", "LOCO_SSR_BLUR", "LOCO_DECALS", "LOCO_GLASS", "LOCO_SKIN", "LOCO_DOF", "LOCO_MOTION_BLUR", "LOCO_CLUSTERS", "LOCO_SPIN", "LOCO_NIGHT_VISION", "LOCO_WALK_AT", "LOCO_SUN_MAP", "LOCO_CASCADE_CULL", "LOCO_GROUND_LAYERS", "LOCO_GROUND_DEBUG", "LOCO_GROUND_HARD", "LOCO_NATURE_DIR", "LOCO_WIND", "LOCO_OCEAN", "LOCO_PREPASS", "LOCO_SHADOW_LOD", "LOCO_TRAIL_LEVEL", "LOCO_COVER", "LOCO_COVER_IMPOSTORS", "LOCO_LOD_TIMED", "LOCO_AIR_KEEP", "LOCO_IMPOSTORS", "LOCO_IMPOSTOR_DEPTH", "LOCO_SHADOW_CARD", "LOCO_DEPTH_REUSE", "LOCO_FRUSTUM", "LOCO_FRAME_MS", "LOCO_RECORD"

# One picture of a view with these switches (kept: asked for again, it is not drawn again).
# (Each switch removed, not set empty: PowerShell 7.7 keeps an empty variable, and the game reads
# an empty LOCO_PREPASS as 0, the pre-pass off in every picture.)
# With $next (seconds): a second picture that much later in the same run, as .NextPx.
function Shot([string]$view, [hashtable]$with = @{}, [string]$seconds = "4", [string]$next = "") {
    $key = $view + "|" + (($with.Keys | Sort-Object | ForEach-Object { "$_=$($with[$_])" }) -join ",") + "|" + $seconds + "|" + $next
    if ($script:shots.ContainsKey($key)) { return $script:shots[$key] }
    foreach ($v in $all) { Remove-Item "env:$v" -ErrorAction SilentlyContinue }
    $env:LOCO_DUST = "0"; $env:LOCO_AUTOEXPOSURE = "0"; $env:LOCO_NIGHT_VISION = "0"  # (the goggles' grain is random too)
    foreach ($k in $with.Keys) { Set-Item "env:$k" $with[$k] }
    $dir  = Join-Path $Out ("s{0:D2}" -f $script:shots.Count)
    $line = & "$PSScriptRoot\scene.ps1" -Only "^$view`$" -Out $dir -Scale 2 -Seconds $seconds -NoNightVision -Next $next -BuildDir $BuildDir | ForEach-Object { "$_" }
    foreach ($v in $all) { Remove-Item "env:$v" -ErrorAction SilentlyContinue }
    $bad = $line | Where-Object { $_ -match '\[error\]|\[critical\]|ERROR' }
    $png = Join-Path $dir "$view.png"
    if (-not (Test-Path $png)) { throw "no picture of $view ($($line -join ' / '))" }
    $first = Pixels $png
    $then = $null
    if ($next) {
        $png2 = Join-Path $dir "$view`_next.png"
        if (-not (Test-Path $png2)) { throw "no second picture of $view ($($line -join ' / '))" }
        $then = (Pixels $png2).Px
    }
    $all1 = $line -join " "
    $shot = [pscustomobject]@{ Px = $first.Px; NextPx = $then; W = $first.W; H = $first.H; Stride = $first.Stride
        Ms      = if ($all1 -match 'avg ([\d\.]+) ms') { [double]$Matches[1] } else { 0.0 }
        SceneMs = if ($all1 -match 'scene ([\d\.]+) \(prepass') { [double]$Matches[1] } else { 0.0 }
        DepthMs = if ($all1 -match 'depth ([\d\.]+), scene') { [double]$Matches[1] } else { 0.0 }  # (the passes before the scene's: shadows, G-buffer, occlusion)
        SunMs   = if ($all1 -match 'sun shadows gpu ([\d\.]+) ms') { [double]$Matches[1] } else { 0.0 }
        SunLine = if ($all1 -match '(casters \d+, left out \d+, wide map \d)') { $Matches[1] } else { "" }
        # (Plants changing level or to their picture at the last count, and summed over every frame.)
        Handing = if ($all1 -match '(\d+) handing over \((\d+) so far\)') { [int]$Matches[1] } else { -1 }
        Handed  = if ($all1 -match '(\d+) handing over \((\d+) so far\)') { [long]$Matches[2] } else { -1 }
        # (The scene pass's draws a frame: what was submitted to it, what of that was off the screen.)
        Objects   = if ($all1 -match 'objects (\d+), off screen (\d+)') { [int]$Matches[1] } else { -1 }
        OffScreen = if ($all1 -match 'objects (\d+), off screen (\d+)') { [int]$Matches[2] } else { -1 }
        Errors  = @($bad)
        Readings = @{} }
    # The level's reading points in the first picture (the lab's rooms): radiance before the post
    # (R, G, B), the screen-space occlusion (Ao) and its grain (Noise), the depth buffer short of the
    # point (Gap, m).
    foreach ($l in $line) {
        if ($l -match 'reading 0 (\S+) ([-\d\.eE+]+) ([-\d\.eE+]+) ([-\d\.eE+]+) ao ([-\d\.]+) noise ([-\d\.]+) gap ([-\d\.]+) px \S+ \S+( hidden)?') {
            $shot.Readings[$Matches[1]] = [pscustomobject]@{ R = [double]$Matches[2]; G = [double]$Matches[3]; B = [double]$Matches[4]
                Ao = [double]$Matches[5]; Noise = [double]$Matches[6]; Gap = [double]$Matches[7]; Hidden = [bool]$Matches[8] }
        }
    }
    $script:shots[$key] = $shot
    $shot
}
function Pixels([string]$png) {
    $bmp  = New-Object System.Drawing.Bitmap $png
    $rect = New-Object System.Drawing.Rectangle 0, 0, $bmp.Width, $bmp.Height
    $data = $bmp.LockBits($rect, [System.Drawing.Imaging.ImageLockMode]::ReadOnly, [System.Drawing.Imaging.PixelFormat]::Format32bppArgb)
    $bytes = New-Object byte[] ($data.Stride * $bmp.Height)
    [System.Runtime.InteropServices.Marshal]::Copy($data.Scan0, $bytes, 0, $bytes.Length)
    $bmp.UnlockBits($data)
    $p = [pscustomobject]@{ Px = $bytes; W = $bmp.Width; H = $bmp.Height; Stride = $data.Stride }
    $bmp.Dispose()
    $p
}
function Changed($a, $b, $region, $thr) { [Img]::Diff($a.Px, $b.Px, $a.W, $a.H, $a.Stride, $region[0], $region[1], $region[2], $region[3], $thr) }
function Sharp($a, $region, $acrossOnly = $false) { [Img]::Sharp($a.Px, $a.W, $a.H, $a.Stride, $region[0], $region[1], $region[2], $region[3], $acrossOnly) }
function Share($a, $region, $kind) { [Img]::Share($a.Px, $a.W, $a.H, $a.Stride, $region[0], $region[1], $region[2], $region[3], $kind) }
function Mean($a, $region) { [Img]::Mean($a.Px, $a.W, $a.H, $a.Stride, $region[0], $region[1], $region[2], $region[3]) }
function Flicker($a, $region) { [Img]::Flicker($a.Px, $a.NextPx, $a.W, $a.H, $a.Stride, $region[0], $region[1], $region[2], $region[3]) }
function Rim($a, $region) { [Img]::Rim($a.Px, $a.W, $a.H, $a.Stride, $region[0], $region[1], $region[2], $region[3]) }
$whole = @(0.0, 0.0, 1.0, 1.0)

function Check([string]$what, [double]$value, [string]$op, [double]$limit, [string]$unit = "") {
    $ok = switch ($op) { "<=" { $value -le $limit } ">=" { $value -ge $limit } }
    if ($ok) { $script:passed++ } else { $script:failed++ }
    "##   {0} {1,-66} {2,9:N3} {3} (want {4} {5:N3})" -f $(if ($ok) { "ok  " } else { "FAIL" }), $what, $value, $unit, $op, $limit
}
function Cost([string]$what, $on, $off) { "##        {0,-66} {1,9:N2} ms ({2:N2} with, {3:N2} without)" -f "cost: $what", ($on.Ms - $off.Ms), $on.Ms, $off.Ms }
function NoErrors($shot, [string]$what) { Check "$what`: shaders compile, nothing fails to load (errors)" $shot.Errors.Count "<=" 0 }
function Wanted([string]$name) { -not $Only -or $name -match $Only }
$pct = 100.0

if (Wanted "water_depth") {
    "## --- the water's depth (the water lab: the beach going down to 4.5 m then 18 m, the 40 m blue hole)"
    # The floor was as sharp and as bright under 11 m of water as under 1 m (the caustics too): the
    # water read as a thin sheet. Now the floor goes soft, then dim, then lost in the water's blue.
    # (A calm sea, 1 m/s: the floor seen through still water. The wind's waves bend and break up
    # what is under them, and their own detail on the surface would be counted as the floor's.)
    $calmSea = @{ LOCO_WIND = "1" }
    $slope = Shot "water_slope" $calmSea; $pit = Shot "water_pit" $calmSea
    NoErrors $slope "water_depth"
    $shallow = Sharp $slope @(0.2, 0.625, 0.8, 0.75); $deep = Sharp $slope @(0.2, 0.375, 0.8, 0.5)
    Check "the beach: floor past the drop-off, its detail over the floor 1 m down (was 1.07; no blur, lost in the water)" ($deep / [Math]::Max($shallow, 1e-6)) "<=" 0.75
    Check "... the shallows still clear (sharpness, 0..255 steps)" (Sharp $slope @(0.2, 0.75, 0.8, 0.875)) ">=" 4.0
    Check "the blue hole: its floor 20-40 m down, sharpness (the 11 m pit's was 6)" (Sharp $pit @(0.2, 0.5, 0.8, 0.875)) "<=" 2.0
    $pitMid = Mean $pit @(0.3, 0.55, 0.6, 0.85)
    Check "... and blue (blue over red: the red gone first)" ($pitMid[2] / [Math]::Max($pitMid[0], 1)) ">=" 8.0
    # The photos (C:\dev\_assets\reference\water): past the drop-off a dark teal (rgb 30,83,89),
    # 0.4 to 0.6 as bright as the shallows over sand; green and blue about even, not navy.
    $shallowMean = Mean $slope @(0.2, 0.625, 0.8, 0.875)
    Check "... deep water over the shallows, brightness (photos 0.4-0.6)" ($pitMid[3] / [Math]::Max($shallowMean[3], 1)) "<=" 0.65
    Check "... (and not black)" ($pitMid[3] / [Math]::Max($shallowMean[3], 1)) ">=" 0.33
    Check "... its green over its blue (photos 0.94; navy would be under 0.6)" ($pitMid[1] / [Math]::Max($pitMid[2], 1)) ">=" 0.75
}
if (Wanted "ocean_waves") {
    "## --- real waves (engine OceanWaves + OceanSurface: Gerstner swells moving the mesh, whitecaps where crests fold)"
    # The sea was a flat mesh with waves only in its shading; foam only at the edges and on random
    # spots. Now the mesh rises and falls as the physics' water does, and crests spill white.
    $sea = Shot "sea_open"; $calm = Shot "sea_open" @{ LOCO_WIND = "2" }; $gale = Shot "sea_open" @{ LOCO_WIND = "11" }
    NoErrors $sea "ocean_waves"
    $water = @(0.0, 0.45, 1.0, 1.0)
    $w2 = Share $calm $water 0; $w7 = Share $sea $water 0; $w11 = Share $gale $water 0
    "##        white on open water: {0:N4} at 2 m/s, {1:N4} at 7, {2:N4} at 11 (share of its pixels)" -f $w2, $w7, $w11
    Check "a light breeze (2 m/s): no whitecaps (white share of the open water)" $w2 "<=" 0.0005
    Check "a moderate breeze (7 m/s): whitecaps (white share)" $w7 ">=" 0.002
    Check "a fresh breeze (11 m/s): more of them (over 7's)" ($w11 / [Math]::Max($w7, 1e-6)) ">=" 1.5
    # A crate out on deep water rides the waves the physics works out: drawn on the water as drawn,
    # how much of it shows stays about the same as it rises and falls. Drawn flat (LOCO_OCEAN=0) it
    # comes clear of the water on the crests and goes under it in the troughs.
    $box = @(0.3, 0.25, 0.7, 0.75)
    $on = @("4", "5.5", "7") | ForEach-Object { Share (Shot "sea_crate" @{} $_) $box 1 }
    $flat = @("4", "5.5", "7") | ForEach-Object { Share (Shot "sea_crate" @{ LOCO_OCEAN = "0" } $_) $box 1 }
    $spread = { param($v) (($v | Measure-Object -Maximum).Maximum - ($v | Measure-Object -Minimum).Minimum) / [Math]::Max(($v | Measure-Object -Average).Average, 1e-6) }
    "##        the crate showing, at 4, 5.5 and 7 s: {0} (drawn flat: {1})" -f (($on | ForEach-Object { "{0:N4}" -f $_ }) -join ", "), (($flat | ForEach-Object { "{0:N4}" -f $_ }) -join ", ")
    # (It tilts with the wave's face too, showing more or less of its sides: some spread either way.)
    Check "a floater on the drawn waves: how much of it shows, its spread over its mean" (& $spread $on) "<=" 0.5
    Check "... on water drawn flat (LOCO_OCEAN=0) out of step: that spread over the drawn waves'" ((& $spread $flat) / [Math]::Max((& $spread $on), 1e-6)) ">=" 2.0
    Check "... (and the crate is there to see)" (($on | Measure-Object -Average).Average) ">=" 0.004
    $plain = Shot "sea_open" @{ LOCO_OCEAN = "0" }
    Cost "the waves' mesh and shading (open sea)" $sea $plain
    Check "cost: the waves, ms (the open sea)" ($sea.Ms - $plain.Ms) "<=" 1.5
}
if (Wanted "ground_layers") {
    "## --- the ground's layered material (engine LayeredMaterial: sand, stones, grass, rock by height, slope, patches)"
    # Each material comes up through the one under it bump by bump: never a line between them,
    # never the two smeared together. The rules' own picture (each layer in a flat colour) says where
    # the edges are: come up tuft by tuft, the edge between sand and grass runs round every tuft,
    # many times the length of a line along the contour (on flat ground, the top of the beach
    # turning to grass: on a slope the light's own crease would be counted too).
    $top = Shot "ground_top"; $rules = Shot "ground_top" @{ LOCO_GROUND_DEBUG = "1" }
    NoErrors $top "ground_layers"
    $s = [Img]::Seams($top.Px, $rules.Px, $top.W, $top.H, $top.Stride, 0.0, 0.4, 1.0, 1.0)
    $hardRules = Shot "ground_top" @{ LOCO_GROUND_HARD = "1"; LOCO_GROUND_DEBUG = "1" }
    $h = [Img]::Seams($hardRules.Px, $hardRules.Px, $top.W, $top.H, $top.Stride, 0.0, 0.4, 1.0, 1.0)
    Check "sand to grass: the edge's length, pixels" $s[2] ">=" 1000
    Check "... over its length cut off at the contour (LOCO_GROUND_HARD: a line)" ($s[2] / [Math]::Max($h[2], 1)) ">=" 3.0
    Check "... (and that line is there to see)" $h[2] ">=" 50
    $shore = Shot "ground_shore"; $plain = Shot "ground_shore" @{ LOCO_GROUND_LAYERS = "0" }
    Check "the beach: textured (its detail over the old ground's, made from noise)" ((Sharp $shore @(0.0, 0.62, 1.0, 1.0)) / [Math]::Max((Sharp $plain @(0.0, 0.62, 1.0, 1.0)), 1e-6)) ">=" 1.5
    $sand = Mean $shore @(0.0, 0.7, 1.0, 1.0); $was = Mean $plain @(0.0, 0.7, 1.0, 1.0)
    Check "... dry sand, not mud: blue over red (it was 0.59 with the textures as they came)" ($sand[2] / [Math]::Max($sand[0], 1)) ">=" 0.7
    Check "... as bright as the old sand, near enough (over it)" ($sand[3] / [Math]::Max($was[3], 1)) ">=" 0.85
    Cost "the layered ground (the beach)" $shore $plain
    Check "cost: the beach, ms (the swash's film mirrors: its reflections most of it)" ($shore.Ms - $plain.Ms) "<=" 3.0
    # The archipelago's forest floor: eight layers (soil, leaves, grass, mud, rock, the sands).
    $forest = Shot "islands_forest"; $forestPlain = Shot "islands_forest" @{ LOCO_GROUND_LAYERS = "0" }
    NoErrors $forest "ground_layers, the archipelago"
    Cost "the layered ground (the forest)" $forest $forestPlain
    Check "cost: the forest floor, ms (from run to run 0.4 to 1.2)" ($forest.Ms - $forestPlain.Ms) "<=" 1.5
    # Off the happy path: the textures not there (the set not downloaded). The old ground, and nothing
    # fails to load.
    $none = Shot "ground_shore" @{ LOCO_NATURE_DIR = (Join-Path $Out "no_nature") }
    NoErrors $none "ground_layers, no textures"
    $d = Changed $none $plain @(0.0, 0.62, 1.0, 1.0) 6
    Check "without the textures: the old ground as it was (changed pixels)" (($d[0] + $d[1]) * $pct) "<=" 1.0 "%"
}
if (Wanted "forest_render") {
    "## --- the dense wood (LOCO_LEVEL=forest): what is cut out laid into the depth first, shadows cast by coarser levels, the mist and the puddles under the crowns"
    $wood = Shot "forest_spawn" @{} "9"
    NoErrors $wood "forest_render"
    # Leaves were shaded once a layer: a crown's pixel ten times over. Laid into the depth first
    # (SceneRenderer::SetCutoutDepthPrepass), each pixel once; the picture the same. (The pre-pass
    # is what runs when the G-buffer's depth is not taken: LOCO_DEPTH_REUSE=0 in both.)
    $pre   = Shot "forest_spawn" @{ LOCO_DEPTH_REUSE = "0" } "9"
    $noPre = Shot "forest_spawn" @{ LOCO_DEPTH_REUSE = "0"; LOCO_PREPASS = "0" } "9"
    NoErrors $noPre "forest_render, no pre-pass"
    $d = Changed $pre $noPre $whole 6
    Check "the depth pre-pass: the same picture (changed pixels)" (($d[0] + $d[1]) * $pct) "<=" 1.0 "%"
    Cost "the depth pre-pass (it saves: under 0)" $pre $noPre
    # (The GPU's own time for the scene pass: the frame's swings by more when the machine is busy.)
    Check "... it saves GPU time in the scene pass, ms (measured 6.4)" ($pre.SceneMs - $noPre.SceneMs) "<=" -2.0
    # The G-buffer's depth copied into the scene pass's (SceneRenderer::SetDepthFromGBuffer): the
    # leaves not laid into the depth a second time, the trunks and the ground shaded only where seen.
    $d = Changed $wood $pre $whole 6
    Check "depth from the G-buffer: the same picture (changed pixels)" (($d[0] + $d[1]) * $pct) "<=" 0.5 "%"
    Check "... it saves GPU time in the scene pass, ms (measured 4.6)" ($wood.SceneMs - $pre.SceneMs) "<=" -2.0
    # The shadow cast by the level the tree would be drawn at four times as far (LodBatch::SetShadowLod).
    $fineShadow = Shot "forest_spawn" @{ LOCO_SHADOW_LOD = "1" } "9"
    $d = Changed $wood $fineShadow $whole 8
    Check "shadows from coarser levels: the same picture (changed pixels)" (($d[0] + $d[1]) * $pct) "<=" 2.0 "%"
    Check "... the sun's shadow maps cost less, ms (measured 5.5)" ($wood.SunMs - $fineShadow.SunMs) "<=" -2.0
    # From 8 m a tree's shadow cast by its impostor card, turned to the sun, not by its 124k-250k
    # leaf triangles (LodBatch::SetShadowCardFrom). The light on the ground stays dappled: its patches
    # move, the brightness does not.
    $leafShadow = Shot "forest_clearing" @{ LOCO_SHADOW_CARD = "0" } "9"
    $cardShadow = Shot "forest_clearing" @{} "9"
    NoErrors $cardShadow "forest_render, shadow cards"
    Check "shadow cards: the sun's shadow maps cost less, ms (measured 8.9)" ($cardShadow.SunMs - $leafShadow.SunMs) "<=" -4.0
    $low = @(0.0, 0.6, 1.0, 1.0)
    Check "... the ground as bright, 0..255 (measured 2.7)" ([Math]::Abs((Mean $cardShadow $low)[3] - (Mean $leafShadow $low)[3])) "<=" 6.0
    Check "... the whole picture as bright, 0..255 (measured 0.6)" ([Math]::Abs((Mean $cardShadow $whole)[3] - (Mean $leafShadow $whole)[3])) "<=" 5.0
    # The mist under the crowns was lit by the open sky: blue. Now grey-green (LevelZone::airLight).
    $mist = Mean $wood @(0.35, 0.25, 0.65, 0.45)
    Check "the mist among the trunks: blue over red (the open sky's was over 1.3)" ($mist[2] / [Math]::Max($mist[0], 1)) "<=" 1.15
    # A puddle under the crowns mirrored the whole open sky: a white hole. Now as much sky as the
    # baked light says is seen from there.
    $pool = Shot "forest_puddle" @{} "9"
    NoErrors $pool "forest_render, the puddle"
    $left = Mean $pool @(0.36, 0.62, 0.40, 0.69); $right = Mean $pool @(0.48, 0.62, 0.54, 0.69)
    Check "the puddle on the trail: brightness (0..255; was 200, the open sky)" ([Math]::Max($left[3], $right[3])) "<=" 90
    # The trail's edge: the trail and the leaves were both half there along it, and the dark soil
    # under both showed as a band. The trail now reaches further out than the leaves come in
    # (MaterialLayerDesc::paintLevel). Drawn white where the soil (layer 0) shows, black elsewhere.
    $soil    = Shot "forest_ground" @{ LOCO_GROUND_DEBUG = "2" } "9"
    $soilWas = Shot "forest_ground" @{ LOCO_GROUND_DEBUG = "2"; LOCO_TRAIL_LEVEL = "0.5" } "9"
    NoErrors $soil "forest_render, one layer drawn alone"
    $band = @(0.25, 0.55, 0.85, 1.0)
    $now = Share $soil $band 2; $was = Share $soilWas $band 2
    "##        the soil showing on and beside the trail (share of pixels): {0:N4} now, {1:N4} with both edges at one level" -f $now, $was
    # (0.49 at the trail's own level, 0.22; the 0.17 once measured was the level read as 0 from an
    # empty variable.)
    Check "the trail's edge: soil showing, over what showed with both edges at one level (0.49)" ($now / [Math]::Max($was, 1e-6)) "<=" 0.6
    Check "... (and it showed then: the view sees the edge; 0.117)" $was ">=" 0.05
    # The ground cover (se::GroundCover): some 43 000 tufts of grass and moss, thinned with
    # distance, each at the level its size on the screen needs. It shows and it holds the frame.
    # (With cards past some 5 m, LOCO_COVER_IMPOSTORS=1: their colour against the tufts', shown.)
    $grass  = Shot "forest_clearing" @{} "9"
    $bare   = Shot "forest_clearing" @{ LOCO_COVER = "0" } "9"
    $cards  = Shot "forest_clearing" @{ LOCO_COVER_IMPOSTORS = "1" } "9"
    NoErrors $grass "forest_render, the ground cover"
    NoErrors $cards "forest_render, the ground cover as cards"
    $low = @(0.0, 0.45, 1.0, 1.0)
    $d = Changed $grass $bare $low 12
    Check "the ground cover: the ground below the horizon changed by it (pixels)" (($d[0] + $d[1]) * $pct) ">=" 20.0 "%"
    Cost "the ground cover (the clearing, its thickest)" $grass $bare
    # (Its GPU time from two of each, the quicker of the two: one alone swings by 1.5 ms.)
    $grass2 = Shot "forest_clearing" @{} "10"; $bare2 = Shot "forest_clearing" @{ LOCO_COVER = "0" } "10"
    $coverMs = [Math]::Min($grass.SceneMs, $grass2.SceneMs) - [Math]::Min($bare.SceneMs, $bare2.SceneMs)
    Check "... GPU time in the scene pass, ms (measured 1.3 to 2.1; every level whole 5.6)" $coverMs "<=" 2.8
    $far = @(0.55, 0.47, 0.98, 0.6)
    $card = Mean $cards $far; $tuft = Mean $grass $far
    "##        the grass 8 to 20 m off, as cards / as tufts: luma {0:N1} / {1:N1}, green over red {2:N2} / {3:N2}; cards cost {4:N2} ms GPU" -f $card[3], $tuft[3], ($card[1] / [Math]::Max($card[0], 1)), ($tuft[1] / [Math]::Max($tuft[0], 1)), ($cards.SceneMs - $bare.SceneMs)
}
if (Wanted "forest_ghosts") {
    "## --- the wood without ghosts: levels handed over in time, impostors from far enough, the air kept from frame to frame"
    # A plant between two levels was drawn as both, each in half of the pixels (a screen pattern),
    # for as long as it stood in the band between them: a lattice over the crowns, still or not.
    # Now it hands over in 0.3 s of the scene's time, then is whole (LodBatch::Add with an id).
    # (12 s: the counts are printed every 240 frames, some 8.5 s here.)
    $still = Shot "forest_spawn" @{} "9"
    $stand = Shot "forest_spawn" @{} "12"
    $walk  = Shot "forest_spawn" @{ LOCO_WALK_AT = "2" } "12"
    NoErrors $walk "forest_ghosts, walking"
    "##        plants handing over, summed over the frames: {0} standing, {1} walking" -f $stand.Handed, $walk.Handed
    Check "the counts read from the log (standing, walking; -1: not printed)" ([Math]::Min($stand.Handed, $walk.Handed)) ">=" 0
    Check "standing still: plants half one level, half the next (summed over the frames)" $stand.Handed "<=" 0
    Check "... walking: plants did change level on the way (summed over the frames)" $walk.Handed ">=" 1
    Check "... walking: none caught half way at the last count (some 0.3 s apart)" $walk.Handing "<=" 40
    # The impostors: two pictures each, the nearest views, were drawn in a lattice; now blended
    # (seImpostorNext). And they began at 4 to 7 m, where a card's flat grey crown shows: now from
    # four times a tree's half width at least (LodModel::SetImpostor, 8 to 14 m).
    # (The leaves cast every tree's shadow in these: without impostors there is no card to cast it,
    # and the cards' own shadow is checked in forest_render.)
    $models = Shot "forest_spawn" @{ LOCO_IMPOSTORS = "0" } "9"
    NoErrors $models "forest_ghosts, models only"
    $leafLit = Shot "forest_spawn" @{ LOCO_SHADOW_CARD = "0" } "9"
    $crowns = @(0.0, 0.0, 1.0, 0.5)
    $n = Sharp $leafLit $crowns; $m = Sharp $models $crowns
    Check "the crowns' fine noise, over the models' alone (1.33 with the lattice)" ($n / [Math]::Max($m, 1e-6)) "<=" 1.08
    # (At the fixed exposure the wood is dark, its crowns' brightness some 16: a step of 6 shows.)
    $d = Changed $leafLit $models $crowns 6
    $near = Shot "forest_spawn" @{ LOCO_IMPOSTOR_DEPTH = "2"; LOCO_SHADOW_CARD = "0" } "9"
    $dn = Changed $near $models $crowns 6
    "##        the crowns changed from models only (pixels): {0:N2} % from 4 half widths, {1:N2} % from 2" -f (($d[0] + $d[1]) * $pct), (($dn[0] + $dn[1]) * $pct)
    Check "... the crowns as drawn with models only (changed pixels, measured 1.79)" (($d[0] + $d[1]) * $pct) "<=" 2.0 "%"
    Check "... and impostors from 2 half widths do change them (the flat crowns: seen; 5.03)" (($dn[0] + $dn[1]) * $pct) ">=" 3.5 "%"
    "##        scene pass GPU: {0:N2} ms with impostors, {1:N2} from 2 half widths, {2:N2} with models only" -f $still.SceneMs, $near.SceneMs, $models.SceneMs
    Check "... impostors save GPU time in the scene pass, ms (measured 8 to 10; 4.9 with the G-buffer's depth)" ($still.SceneMs - $models.SceneMs) "<=" -4.0
    # The air's light (god rays) was worked out again each frame with a fresh jitter: grain that
    # crawled. Now the jitter steps by the golden ratio and each frame keeps 0.9 of the frames before,
    # re-projected (VolumetricPass::Keep, volumetric_resolve.frag).
    $air = Shot "forest_clearing" @{} "9" "0.05"
    $raw = Shot "forest_clearing" @{ LOCO_AIR_KEEP = "0" } "9" "0.05"
    NoErrors $air "forest_ghosts, the air kept"
    $f = Flicker $air $whole; $f0 = Flicker $raw $whole
    "##        the clearing from one frame to the next 0.05 s on (mean step, 0..255): {0:N2} kept, {1:N2} not" -f $f, $f0
    Check "the air from frame to frame, over not keeping it (the wind's leaves move in both)" ($f / [Math]::Max($f0, 1e-6)) "<=" 0.5
    $ma = (Mean $air $whole)[3]; $mr = (Mean $raw $whole)[3]
    Check "... the air as bright kept as not (brightness, share apart)" ([Math]::Abs($ma - $mr) / [Math]::Max($mr, 1)) "<=" 0.03
    # Kept from frames before, the air trailed round the player while the camera swung: a dark
    # ring. The frames before are taken only within a tenth of the depth of the pixel's own.
    # (Stepped frames, LOCO_RECORD: the same swing in both, the eye's exposure too. It is on here:
    # at the fixed one the wood is too dark to find the mannequin's blue.)
    $swing  = Shot "forest_spawn" @{ LOCO_SPIN = "90"; LOCO_AUTOEXPOSURE = "1"; LOCO_RECORD = (Join-Path $Out "swing_kept.mp4") } "3.8"
    $swing0 = Shot "forest_spawn" @{ LOCO_SPIN = "90"; LOCO_AUTOEXPOSURE = "1"; LOCO_RECORD = (Join-Path $Out "swing_raw.mp4"); LOCO_AIR_KEEP = "0" } "3.8"
    $r = Rim $swing $whole; $r0 = Rim $swing0 $whole
    "##        round the player swinging (2..5 px out, 9..20 px out): {0:N1} / {1:N1} kept, {2:N1} / {3:N1} not ({4} px of it)" -f $r[0], $r[1], $r0[0], $r0[1], $r[2]
    Check "... the player found in the picture (pixels)" $r[2] ">=" 200
    Check "swinging: the ring round the player darker than without kept air by (0..255)" (($r0[0] - $r0[1]) - ($r[0] - $r[1])) "<=" 1.0
}
if (Wanted "frustum") {
    "## --- what is off the screen not drawn (SceneRenderer's frustum culling, each mesh by the sphere round its own box)"
    # Off in the game while the engine culled by a unit sphere at each mesh's origin (a level's
    # meshes are built in world coordinates: their origin is the world's). LOCO_FRUSTUM=0: all drawn.
    # Every step 16.7 ms whatever the frame took (LOCO_FRAME_MS), so that both pictures are of the
    # same moment: with steps as long as the frames, two pictures with nothing changed differed by
    # 0.1% of their pixels here and 15% with the camera swinging.
    # (The test scenes only: their content stays as it is. The least share of what is submitted that
    # must be found off the screen in each, under what was measured: 0.79, 0.78, 0.10.)
    $least = [ordered]@{ gym_spawn = 0.5; apartment_kitchen = 0.5; lab_spheres = 0.05 }
    foreach ($v in $least.Keys) {
        $on  = Shot $v @{ LOCO_FRAME_MS = "16.7-16.7" } "4"
        $off = Shot $v @{ LOCO_FRAME_MS = "16.7-16.7"; LOCO_FRUSTUM = "0" } "4"
        NoErrors $on "$v, culled"
        $d = Changed $on $off $whole 8
        Check "$v`: the same picture culled (changed pixels)" (($d[0] + $d[1]) * $pct) "<=" 0.01 "%"
        "##        {0}: {1} of {2} objects off the screen" -f $v, $on.OffScreen, $on.Objects
        Check "... objects off the screen left out (share)" ($on.OffScreen / [Math]::Max($on.Objects, 1)) ">=" $least[$v]
    }
    # What it saves, with steps as long as the frames (with fixed steps the frame's time is the step's).
    $on  = Shot "gym_spawn" @{} "4"
    $off = Shot "gym_spawn" @{ LOCO_FRUSTUM = "0" } "4"
    Cost "frustum culling at the spawn (it saves: under 0)" $on $off
    Check "... the frame saves, ms (measured 6.1)" ($on.Ms - $off.Ms) "<=" -2.5
    # The player's camera swinging at 180 degrees a second (LOCO_SPIN), caught mid-swing: what comes
    # in at the screen's edge is drawn from the frame it does (the frame's own view is culled by).
    $on  = Shot "lab_spin" @{ LOCO_SPIN = "180"; LOCO_FRAME_MS = "16.7-16.7" } "3.8"
    $off = Shot "lab_spin" @{ LOCO_SPIN = "180"; LOCO_FRAME_MS = "16.7-16.7"; LOCO_FRUSTUM = "0" } "3.8"
    $d = Changed $on $off $whole 8
    Check "swinging: the same picture culled (changed pixels)" (($d[0] + $d[1]) * $pct) "<=" 0.01 "%"
    "##        swinging: {0} of {1} objects off the screen" -f $on.OffScreen, $on.Objects
}
if (Wanted "lab_ao") {
    "## --- the occlusion room (docs/lab_pbr.md): the screen's occlusion against the closed forms, grey under an even grey sky"
    # The pass counts what is nearer than 0.4 of its radius (0.6 m) whole, then less, and nothing
    # past the radius: the truth for it lies between the closed form cut at 0.24 m (the lightest)
    # and at 0.6 m. A ball wholly within 0.24 m has one answer whatever the cut.
    # (The world volume off: its probes are a light of their own, and they darken the feet of these
    # thin walls in blotches; the screen's occlusion is the same either way.)
    $fixed = @{ LOCO_FRAME_MS = "16.7-16.7"; LOCO_WORLD_GI = "0" }
    function AoShot([string]$view, [hashtable]$with = @{}) {
        $both = $fixed + $with
        $s = Shot $view $both
        foreach ($k in $both.Keys) { Remove-Item "env:$k" -ErrorAction SilentlyContinue }  # (not all in $all)
        $s
    }
    function Wall([double]$a, [double]$R) { if ($a -ge $R) { 1.0 } else { $t = $a / $R; 1.0 - ([math]::Acos($t) - $t * [math]::Sqrt(1.0 - $t * $t)) / [math]::PI } }
    function Corner([double]$a, [double]$R) {
        if ($a -ge $R) { return 1.0 }
        $t = $a / $R; $u = [math]::Sqrt(1.0 - $t * $t)
        $seg = [math]::Acos($t) - $t * $u   # the disc beyond one wall's line (cosine-weighted directions it stops)
        $F = { param($x) ($x * [math]::Sqrt(1.0 - $x * $x) + [math]::Asin($x)) / 2.0 }
        $both = (& $F $u) - (& $F $t) - $t * ($u - $t)   # beyond both lines
        1.0 - (2.0 * $seg - $both) / [math]::PI
    }
    $views = [ordered]@{ ao_ball = "ao_ball_"; ao_wall = "ao_wall|ao_noise"; ao_corner = "ao_corner"; ao_halo = "ao_halo|ao_ring" }
    $rd = @{}
    foreach ($v in $views.Keys) {
        $s = AoShot $v
        NoErrors $s $v
        $mine = @($s.Readings.Keys | Where-Object { $_ -match "^($($views[$v]))" })
        $seen = @($mine | Where-Object { -not $s.Readings[$_].Hidden })
        Check "$v`: its readings on the screen, none covered (of $($mine.Count))" $seen.Count ">=" ([math]::Max(2, $mine.Count))
        foreach ($k in $seen) { $rd[$k] = $s.Readings[$k] }
    }
    if ($rd.ContainsKey("ao_ball_x40")) {
        "##        open floor: radiance {0:N4} (albedo 0.5 x sky 0.5 = 0.25, the rest its sheen), occlusion {1:N3}" -f $rd["ao_ball_x40"].R, $rd["ao_ball_x40"].Ao
        Check "open floor seen whole (occlusion)" $rd["ao_ball_x40"].Ao ">=" 0.98
        Check "... radiance over albedo x sky, at most" ($rd["ao_ball_x40"].R / 0.25) "<=" 1.10
        Check "... at least" ($rd["ao_ball_x40"].R / 0.25) ">=" 0.95
    }
    # The ball, r 0.1 on the floor: 1 - (r / sqrt(s² + r²))³ at s from where it touches.
    $worst = 0.0
    foreach ($k in "ao_ball_x10", "ao_ball_x15", "ao_ball_x20", "ao_ball_z10") {
        if (-not $rd.ContainsKey($k)) { continue }
        $sx = [double]($k.Substring(9)) / 100.0
        $truth = 1.0 - [math]::Pow(0.1 / [math]::Sqrt($sx * $sx + 0.01), 3.0)
        "##        {0,-16} {1:N3} (closed form {2:N3}, off {3:+0.000;-0.000})" -f $k, $rd[$k].Ao, $truth, ($rd[$k].Ao - $truth)
        $worst = [math]::Max($worst, [math]::Abs($rd[$k].Ao - $truth))
    }
    Check "ball: furthest from the closed form (the pass takes what is behind the ball as solid)" $worst "<=" 0.10
    if ($rd.ContainsKey("ao_ball_x10") -and $rd.ContainsKey("ao_ball_z10")) {
        Check "... beside and in front at s = r, their mean against 0.646 (off)" ([math]::Abs(($rd["ao_ball_x10"].Ao + $rd["ao_ball_z10"].Ao) / 2.0 - 0.646)) "<=" 0.04
    }
    # The wall and the corner: between the cut at 0.6 m and at 0.24 m (above it: lighter than any).
    $over = 0.0; $under = 0.0
    $wall = @{ ao_wall_3 = 0.03; ao_wall_10 = 0.1; ao_wall_20 = 0.2; ao_wall_30 = 0.3; ao_wall_45 = 0.45; ao_wall_80 = 0.8; ao_wallup_10 = 0.1; ao_wallup_30 = 0.3; ao_corner_edge = 0.03 }
    foreach ($k in ($wall.Keys | Sort-Object)) {
        if (-not $rd.ContainsKey($k)) { continue }
        $lo = Wall $wall[$k] 0.6; $hi = Wall $wall[$k] 0.24
        "##        {0,-16} {1:N3} (closed form {2:N3} to {3:N3})" -f $k, $rd[$k].Ao, $lo, $hi
        $over = [math]::Max($over, $rd[$k].Ao - $hi); $under = [math]::Max($under, $lo - $rd[$k].Ao)
    }
    if ($rd.ContainsKey("ao_corner_foot")) {
        $lo = Corner 0.03 0.6; $hi = Corner 0.03 0.24
        "##        {0,-16} {1:N3} (closed form {2:N3} to {3:N3})" -f "ao_corner_foot", $rd["ao_corner_foot"].Ao, $lo, $hi
        $over = [math]::Max($over, $rd["ao_corner_foot"].Ao - $hi); $under = [math]::Max($under, $lo - $rd["ao_corner_foot"].Ao)
    }
    Check "wall and corner: lighter than the lightest closed form by (the creases)" $over "<=" 0.08
    Check "... darker than the darkest by" $under "<=" 0.02
    if ($rd.ContainsKey("ao_wall_10") -and $rd.ContainsKey("ao_wallup_10")) {
        Check "... the floor by the wall as the wall by the floor (10 cm; off)" ([math]::Abs($rd["ao_wall_10"].Ao - $rd["ao_wallup_10"].Ao)) "<=" 0.02
    }
    # No ring: the far wall beside the box's and the pole's outlines. 1 m up nothing is within the
    # pass's reach (1); 0.4 m up the floor's share, the same beside each (not against a point
    # further along the wall: seen more slantwise, the pass reads it darker).
    $up = @($rd.Keys | Where-Object { $_ -match '^ao_halo_.*100$' } | ForEach-Object { $rd[$_].Ao })
    $low = @($rd.Keys | Where-Object { $_ -match '^ao_halo_.*40$' } | ForEach-Object { $rd[$_].Ao })
    Check "far wall 1 m up beside the box and the pole: open (the least)" $(if ($up.Count -eq 4) { ($up | Measure-Object -Minimum).Minimum } else { 0.0 }) ">=" 0.99
    Check "... 0.4 m up, beside each alike (spread)" $(if ($low.Count -eq 4) { ($low | Measure-Object -Maximum).Maximum - ($low | Measure-Object -Minimum).Minimum } else { 1.0 }) "<=" 0.01
    $shelf = if ($rd.ContainsKey("ao_ring_shelf") -and $rd.ContainsKey("ao_ring_away")) { $rd["ao_ring_away"].Ao - $rd["ao_ring_shelf"].Ao } else { 1.0 }
    Check "... beside the end of the shelf's crease, darker by" $shelf "<=" 0.05
    $plain = AoShot "ao_halo" @{ LOCO_AO_BILATERAL = "0" }
    $plainRing = $plain.Readings["ao_ring_away"].Ao - $plain.Readings["ao_ring_shelf"].Ao
    Check "... the plain box blur (to compare) darkens it by more (the check sees a ring)" $plainRing ">=" ($shelf + 0.02)
    # The grain left by the slices' 4 x 4 pattern, about a plane over 13 x 13 pixels by the wall.
    if ($rd.ContainsKey("ao_noise_wall")) {
        Check "grain by the wall (spread about a plane)" $rd["ao_noise_wall"].Noise "<=" 0.004
        $odd = AoShot "ao_wall" @{ LOCO_AO_BLUR = "3" }
        Check "... an odd blur (3) leaves more (the check sees it)" $odd.Readings["ao_noise_wall"].Noise ">=" (2.0 * $rd["ao_noise_wall"].Noise)
        $wide = AoShot "ao_wall" @{ LOCO_AO_BLUR = "4" }
        Cost "the blur 4 wide against 2 (the passes before the scene)" ([pscustomobject]@{ Ms = $wide.DepthMs }) ([pscustomobject]@{ Ms = (AoShot "ao_wall").DepthMs })
        Check "... 4 wide reads the same (occlusion by the wall, off)" ([math]::Abs($wide.Readings["ao_wall_10"].Ao - $rd["ao_wall_10"].Ao)) "<=" 0.01
    }
    if ($rd.ContainsKey("ao_ball_x10")) {
        "##        radiance by the ball over the open floor {0:N3}, its occlusion {1:N3} (the floor's albedo gives some back: multi-bounce)" -f ($rd["ao_ball_x10"].R / $rd["ao_ball_x40"].R), $rd["ao_ball_x10"].Ao
    }
}

if (Wanted "sky") {
    "## --- sky (worked out from the air)"
    $s = Shot "lab_shadows"
    NoErrors $s "sky"
    $top = Mean $s @(0.0, 0.0, 1.0, 0.06); $horizon = Mean $s @(0.5, 0.19, 1.0, 0.22); $shade = Mean $s @(0.40, 0.53, 0.50, 0.62); $sunlit = Mean $s @(0.12, 0.73, 0.38, 0.80)
    Check "overhead: blue over red" ($top[2] / [Math]::Max($top[0], 1)) ">=" 1.6
    Check "the horizon: brighter than overhead" ($horizon[3] / [Math]::Max($top[3], 1)) ">=" 1.15
    Check "... and paler than overhead (its blue over red, as a share)" (($horizon[2] / [Math]::Max($horizon[0], 1)) / ($top[2] / [Math]::Max($top[0], 1))) "<=" 0.85
    Check "a shadow in the open: blue over red (it was 5.1 under the three colours)" ($shade[2] / [Math]::Max($shade[0], 1)) "<=" 3.8
    Check "... and darker than the sunlit ground beside it" ($shade[3] / [Math]::Max($sunlit[3], 1)) "<=" 0.6
}
if (Wanted "ghost") {
    "## --- the body in the picture's depth (seen from low, against the sky)"
    # The depth every effect reads once held the body as it was modelled, arms out, beside the body
    # as it stands: fog and reflections drew that second body as a pale ghost on the sky.
    $s = Shot "gym_player"
    NoErrors $s "ghost"
    $near = ((Mean $s @(0.41, 0.62, 0.455, 0.76))[3] + (Mean $s @(0.555, 0.62, 0.60, 0.76))[3]) / 2
    $far  = ((Mean $s @(0.33, 0.62, 0.375, 0.76))[3] + (Mean $s @(0.635, 0.62, 0.68, 0.76))[3]) / 2
    Check "the sky beside the arms: as the sky further off (it was 1.022 with the ghost)" ($near / [Math]::Max($far, 1)) "<=" 1.01
    Check "... (and no darker)" ($near / [Math]::Max($far, 1)) ">=" 0.99
}
if (Wanted "walk") {
    "## --- a body that walks is lit as one that stands"
    # It was drawn before the frame's shadow maps were, and read the last frame's: walking away from
    # the sun its back was shadowed by itself as it stood a frame ago, dark and speckled.
    $still = Shot "gym_walk" @{} "5"; $walking = Shot "gym_walk" @{ LOCO_WALK_AT = "2.5" } "5"
    NoErrors $walking "walk"
    $body = @(0.45, 0.30, 0.55, 0.62)
    $a = Mean $still $body; $b = Mean $walking $body
    Check "the back, walking over standing (brightness)" ($b[3] / [Math]::Max($a[3], 1)) ">=" 0.9
    Check "... as smooth (no speckles: sharpness, walking over standing)" ((Sharp $walking $body) / [Math]::Max((Sharp $still $body), 1e-6)) "<=" 1.5
}
if (Wanted "contact") {
    "## --- shadows of what touches"
    $on = Shot "lab_spheres"; $off = Shot "lab_spheres" @{ LOCO_CONTACT = "0" }
    NoErrors $on "contact"
    $d = Changed $on $off $whole 8
    Check "balls on steps: darker somewhere (the contact)" ($d[0] * $pct) ">=" 0.05 "%"
    Check "... but not a large part of the picture" ($d[0] * $pct) "<=" 3.0 "%"
    Check "... and nothing brighter" ($d[1] * $pct) "<=" 0.05 "%"
    $pon = Shot "lab_player"; $poff = Shot "lab_player" @{ LOCO_CONTACT = "0" }
    $body = Changed $pon $poff @(0.38, 0.08, 0.62, 0.60) 8
    Check "a body in the sun: not stippled by it (changed on the body)" (($body[0] + $body[1]) * $pct) "<=" 0.5 "%"
    Cost "contact shadows" $on $off
}
if (Wanted "bounce") {
    "## --- light bounced off what is not baked"
    $on = Shot "lab_spheres"; $off = Shot "lab_spheres" @{ LOCO_BOUNCE = "0" }
    $d = Changed $on $off $whole 4
    Check "balls in the open (nothing baked): brighter where they face each other and the steps" ($d[1] * $pct) ">=" 3.0 "%"
    Check "... and nothing darker" ($d[0] * $pct) "<=" 0.3 "%"
    $ron = Shot "bake_noise"; $roff = Shot "bake_noise" @{ LOCO_BOUNCE = "0" }
    $r = Changed $ron $roff $whole 4
    Check "a baked room: unchanged (its bounce is not counted twice)" (($r[0] + $r[1]) * $pct) "<=" 0.3 "%"
    # A lamp's tube glows on the screen and is no baked surface: its light is the lamp's, already
    # there. Taken from the screen too, a few rays in a hundred found it and left bright specks on
    # the wall beside it.
    $ton = Shot "bake_mirror"; $toff = Shot "bake_mirror" @{ LOCO_BOUNCE = "0" }
    $t = Changed $ton $toff $whole 4
    Check "a room lit by a tube: brighter nowhere much (the tube's light is not taken from the screen as well)" ($t[1] * $pct) "<=" 1.0 "%"
    Cost "bounce" $on $off
}
if (Wanted "ssgi") {
    "## --- SSGI: the same bounce, out to 8 m (it takes the place of the 2 m one)"
    $on = Shot "lab_spheres" @{ LOCO_SSGI = "1" }; $off = Shot "lab_spheres" @{ LOCO_BOUNCE = "0" }
    $d = Changed $on $off $whole 4
    Check "balls in the open (nothing baked): brighter where they face each other and the steps" ($d[1] * $pct) ">=" 3.0 "%"
    Check "... and nothing darker" ($d[0] * $pct) "<=" 0.3 "%"
    $ron = Shot "bake_noise" @{ LOCO_SSGI = "1" }; $roff = Shot "bake_noise" @{ LOCO_BOUNCE = "0" }
    $r = Changed $ron $roff $whole 4
    Check "a baked room: unchanged (its bounce is not counted twice)" (($r[0] + $r[1]) * $pct) "<=" 0.3 "%"
    $ton = Shot "bake_mirror" @{ LOCO_SSGI = "1" }; $toff = Shot "bake_mirror" @{ LOCO_BOUNCE = "0" }
    $t = Changed $ton $toff $whole 4
    Check "a room lit by a tube: brighter nowhere much" ($t[1] * $pct) "<=" 1.0 "%"
    # The pass it replaced lit every surface it met by the sun, shadow or not, and divided by the
    # rays that met something: the stairs came out washed and blotched, ghosts on the floor.
    $gon = Shot "gym_spawn" @{ LOCO_SSGI = "1" }; $goff = Shot "gym_spawn"
    $g = Changed $gon $goff $whole 10
    Check "the test level (baked): pixels changed by more than 10 of 255" (($g[0] + $g[1]) * $pct) "<=" 1.0 "%"
    Cost "ssgi" $on (Shot "lab_spheres")
}
if (Wanted "blur") {
    "## --- reflections blurred by roughness"
    $on = Shot "lab_spheres"; $off = Shot "lab_spheres" @{ LOCO_SSR_BLUR = "0" }
    $d = Changed $on $off $whole 3
    Check "balls from mirror to matt: some reflections change" (($d[0] + $d[1]) * $pct) ">=" 0.05 "%"
    Check "... the picture as bright as before (with over without)" ($d[2] / [Math]::Max($d[3], 1)) ">=" 0.99
    Check "... (and no brighter)" ($d[2] / [Math]::Max($d[3], 1)) "<=" 1.01
    $mon = Shot "bake_mirror"; $moff = Shot "bake_mirror" @{ LOCO_SSR_BLUR = "0" }
    $m = Changed $mon $moff $whole 10
    Check "a mirror floor: stays a mirror (changed)" (($m[0] + $m[1]) * $pct) "<=" 2.0 "%"
    Cost "blurred reflections" $on $off
}
if (Wanted "marks") {
    "## --- marks on the ground (two holes, a stain, a skid)"
    $on = Shot "lab_marks"; $off = Shot "lab_marks" @{ LOCO_DECALS = "0" }
    NoErrors $on "marks"
    $d = Changed $on $off $whole 12
    Check "darker where the marks are" ($d[0] * $pct) ">=" 0.3 "%"
    Check "... and only there" ($d[0] * $pct) "<=" 10.0 "%"
    Check "... nothing much brighter (a hole's chipped rim is)" ($d[1] * $pct) "<=" 0.3 "%"
    # Seen from this side the skid is on the left, the stain in the middle, the holes on the right.
    Check "the skid (left third)" ((Changed $on $off @(0.0, 0.2, 0.37, 0.8) 12)[0] * $pct) ">=" 0.2 "%"
    Check "the stain (middle)" ((Changed $on $off @(0.40, 0.3, 0.62, 0.7) 12)[0] * $pct) ">=" 0.5 "%"
    Check "the holes (right third)" ((Changed $on $off @(0.62, 0.3, 1.0, 0.75) 12)[0] * $pct) ">=" 0.01 "%"
    Cost "marks" $on $off
}
if (Wanted "glass") {
    "## --- glass"
    $on = Shot "apartment_living"; $off = Shot "apartment_living" @{ LOCO_GLASS = "0" }
    NoErrors $on "glass"
    $window = Changed $on $off @(0.66, 0.2, 0.98, 0.5) 4
    Check "the sky through the pane: a little darker (with over without)" ($window[2] / [Math]::Max($window[3], 1)) "<=" 0.998
    Check "... but let through (nine tenths of it)" ($window[2] / [Math]::Max($window[3], 1)) ">=" 0.85
    $room = Changed $on $off @(0.0, 0.2, 0.5, 1.0) 8
    Check "the room away from the glass: unchanged" (($room[0] + $room[1]) * $pct) "<=" 1.0 "%"
    Cost "glass" $on $off
}
if (Wanted "skin") {
    "## --- light under the skin"
    $on = Shot "lab_player"; $off = Shot "lab_player" @{ LOCO_SKIN = "0" }
    $body = Changed $on $off @(0.38, 0.08, 0.62, 0.95) 1.5
    Check "the body: softer where light turns to shade (changed)" (($body[0] + $body[1]) * $pct) ">=" 0.3 "%"
    Check "... light added, none taken (with over without)" ($body[2] / [Math]::Max($body[3], 1)) ">=" 0.999
    $rest = Changed $on $off @(0.0, 0.0, 0.25, 1.0) 6
    Check "the ground and the sky beside it: unchanged" (($rest[0] + $rest[1]) * $pct) "<=" 0.3 "%"
}
if (Wanted "dof") {
    "## --- depth of field (focus 2.6 m, on the balls)"
    $on = Shot "lab_spheres" @{ LOCO_DOF = "2.6,0.3" }; $off = Shot "lab_spheres"
    NoErrors $on "depth of field"
    $far = @(0.46, 0.10, 0.60, 0.20); $focus = @(0.0, 0.42, 1.0, 0.72)
    Check "far off (the small balls on the horizon): blurred (sharpness with over without)" ((Sharp $on $far) / [Math]::Max((Sharp $off $far), 1e-6)) "<=" 0.7
    Check "in focus (the row of balls): as sharp as without" ((Sharp $on $focus) / [Math]::Max((Sharp $off $focus), 1e-6)) ">=" 0.85
    $d = Changed $on $off $whole 255
    Check "... and the picture as bright (with over without)" ($d[2] / [Math]::Max($d[3], 1)) ">=" 0.985
    Cost "depth of field" $on $off
}
if (Wanted "motion") {
    "## --- motion blur (the camera's own)"
    $still = Shot "lab_shadows" @{ LOCO_MOTION_BLUR = "0.5" }; $plain = Shot "lab_shadows"
    NoErrors $still "motion blur"
    $d = Changed $still $plain $whole 8
    Check "a camera standing still: sharp (changed)" (($d[0] + $d[1]) * $pct) "<=" 0.5 "%"
    # The player's own camera swinging at 180 degrees a second (LOCO_SPIN: from 2 to 4 s), caught mid-swing.
    $swing = Shot "lab_spin" @{ LOCO_SPIN = "180"; LOCO_MOTION_BLUR = "0.5" } "3.8"; $swingPlain = Shot "lab_spin" @{ LOCO_SPIN = "180" } "3.8"
    Check "a camera swinging: smeared across (sharpness across, with over without)" ((Sharp $swing $whole $true) / [Math]::Max((Sharp $swingPlain $whole $true), 1e-6)) "<=" 0.75
    $b = Changed $swing $swingPlain $whole 255
    Check "... and the picture as bright (with over without)" ($b[2] / [Math]::Max($b[3], 1)) ">=" 0.95
    Check "... (and no brighter)" ($b[2] / [Math]::Max($b[3], 1)) "<=" 1.05
}
if (Wanted "clusters") {
    "## --- lamps sorted by where they reach"
    foreach ($view in "apartment_kitchen", "bake_lamps", "yard_hangar") {
        $on = Shot $view @{ LOCO_CLUSTERS = "1" }; $off = Shot $view @{ LOCO_CLUSTERS = "0" }  # (1: sorted even with few lamps, as here)
        $d = Changed $on $off $whole 8
        Check "$view`: the same picture as with every lamp for every pixel (changed)" (($d[0] + $d[1]) * $pct) "<=" 0.6 "%"
        Cost "sorting ($view)" $on $off
    }
}
if (Wanted "sun") {
    "## --- the sun's shadow: the cascades alone, each with only what can shadow it"
    # (Before: the single wide map drawn too, though nothing reads it with the cascades on, and every
    # caster drawn into all four cascades.)
    foreach ($view in "gym_spawn", "gym_track", "lab_shadows") {
        $now = Shot $view; $was = Shot $view @{ LOCO_SUN_MAP = "1"; LOCO_CASCADE_CULL = "0" }
        NoErrors $now "$view"
        $d = Changed $now $was $whole 6
        Check "$view`: the same picture as before (changed)" (($d[0] + $d[1]) * $pct) "<=" 0.3 "%"
        Cost "the frame ($view, now against before; the GPU's clock moves with its load)" $now $was
        # The pass itself, timed on the GPU: it is what was taken out of it that has to show.
        Check "$view`: the GPU's time for the sun's shadow maps, of what it was" ($now.SunMs / [Math]::Max($was.SunMs, 0.001)) "<=" 0.95
        "##        {0,-66} {1,9:N3} ms now ({2}), {3:N3} ms before ({4})" -f "... the sun's shadow maps on the GPU", $now.SunMs, $now.SunLine, $was.SunMs, $was.SunLine
    }
}
"## ==== render checks: {0} passed, {1} failed ({2} pictures)" -f $script:passed, $script:failed, $script:shots.Count
if (-not $Keep) { Remove-Item $Out -Recurse -Force -ErrorAction SilentlyContinue }
if ($script:failed -gt 0) { exit 1 }
