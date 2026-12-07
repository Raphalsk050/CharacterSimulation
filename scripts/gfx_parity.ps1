# Pixel differences between two gallery captures (scripts\run.ps1 -Gallery -Capture <dir>), stage by
# stage: mean absolute difference (0..255, all channels), share of pixels off by more than 8 in some
# channel, and the largest difference. Used to check the Vulkan backend against GL: two GL captures
# of the same build give the noise floor (TAA, particles and animation timing differ a little).
#   scripts\gfx_parity.ps1 -A C:\dev\_build\gta-vulkan\cap\parity\gl_a -B ...\vk_a
#   scripts\gfx_parity.ps1 -Capture ...\vk_a -BuildDir C:\dev\_build\gta-vulkan -Gfx vulkan   # captures first
#   scripts\gfx_parity.ps1 -Check   # GL and Vulkan on the still stages, exit 1 past mean 2 (Vulkan
#   sits at 0.3 to 0.7 there; SSAO reading the wrong texture gave 8.4)
param([string]$A, [string]$B, [string]$Capture = "", [string]$BuildDir = "C:\dev\_build\gta-vulkan",
      [string]$Gfx = "gl", [string]$Only = "", [double]$MeanLimit = -1, [switch]$Check)

if ($Check) {
    $root  = Join-Path $env:TEMP "gfx_parity_check"
    $still = "idle,agachado_parado,na_parede,caixote_parado"
    Remove-Item $root -Recurse -Force -ErrorAction SilentlyContinue
    & $PSCommandPath -Capture "$root\gl" -BuildDir $BuildDir -Gfx gl -Only $still | Out-Null
    & $PSCommandPath -A "$root\gl" -Capture "$root\vk" -BuildDir $BuildDir -Gfx vulkan -Only $still -MeanLimit 2
    $code = $LASTEXITCODE
    "parity check: $(if ($code -eq 0) { 'pass' } else { 'FAIL' })"
    exit $code
}

$ErrorActionPreference = "Stop"
if ($Capture) {
    $env:LOCO_DUST = "0"; $env:LOCO_AUTOEXPOSURE = "0"; $env:LOCO_NIGHT_VISION = "0"
    if ($Gfx -eq "gl") { Remove-Item env:SE_GFX -ErrorAction SilentlyContinue } else { $env:SE_GFX = $Gfx }
    New-Item -ItemType Directory -Force $Capture | Out-Null
    & "$PSScriptRoot\run.ps1" -NoBuild -Gallery -Only $Only -Capture $Capture -BuildDir $BuildDir | Out-Null
    Remove-Item env:SE_GFX -ErrorAction SilentlyContinue
    "captured $((Get-ChildItem $Capture -Filter *.png).Count) png ($Gfx)"
    if (-not $B) { $B = $Capture }
}
if (-not $A -or -not $B) { return }

Add-Type -AssemblyName System.Drawing
Add-Type -TypeDefinition @"
public static class Px {
    // { mean |a-b| over every channel, share of pixels with a channel off by more than 8, max |a-b| }
    public static double[] Diff(byte[] a, byte[] b, int w, int h, int stride) {
        double sum = 0; long off = 0; int max = 0;
        for (int y = 0; y < h; ++y) for (int x = 0; x < w; ++x) {
            int i = y * stride + x * 4, worst = 0;
            for (int c = 0; c < 3; ++c) { int d = System.Math.Abs(a[i + c] - b[i + c]); sum += d; if (d > worst) worst = d; }
            if (worst > 8) ++off; if (worst > max) max = worst;
        }
        long n = (long)w * h; return new double[] { sum / (3.0 * n), (double)off / n, max };
    }
}
"@
function Bytes($path) {
    $bmp = [System.Drawing.Bitmap]::FromFile($path)
    try {
        $r = New-Object System.Drawing.Rectangle 0, 0, $bmp.Width, $bmp.Height
        $d = $bmp.LockBits($r, [System.Drawing.Imaging.ImageLockMode]::ReadOnly, [System.Drawing.Imaging.PixelFormat]::Format32bppArgb)
        $buf = New-Object byte[] ($d.Stride * $bmp.Height)
        [System.Runtime.InteropServices.Marshal]::Copy($d.Scan0, $buf, 0, $buf.Length)
        $bmp.UnlockBits($d)
        return @{ B = $buf; W = $bmp.Width; H = $bmp.Height; S = $d.Stride }
    } finally { $bmp.Dispose() }
}

$worst = 0.0; $missing = 0; $rows = @()
foreach ($fa in Get-ChildItem $A -Filter *.png | Sort-Object Name) {
    $fb = Join-Path $B $fa.Name
    if (-not (Test-Path $fb)) { "{0,-34} missing in B" -f $fa.BaseName; $missing++; continue }
    $x = Bytes $fa.FullName; $y = Bytes $fb
    if ($x.W -ne $y.W -or $x.H -ne $y.H) { "{0,-34} size {1}x{2} vs {3}x{4}" -f $fa.BaseName, $x.W, $x.H, $y.W, $y.H; $missing++; continue }
    $d = [Px]::Diff($x.B, $y.B, $x.W, $x.H, $x.S)
    $rows += "{0,-34} mean {1,6:N2}  off>8 {2,6:P1}  max {3,3}" -f $fa.BaseName, $d[0], $d[1], $d[2]
    if ($d[0] -gt $worst) { $worst = $d[0] }
}
$rows
"worst mean {0:N2}, {1} missing or resized" -f $worst, $missing
if ($MeanLimit -ge 0 -and ($worst -gt $MeanLimit -or $missing -gt 0)) { exit 1 }
