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
    // What two pictures hold that a third (the same place without it) does not, outline against
    // outline: a pixel is held where its colour is off the third's by over `thr` (the three
    // channels' differences summed); the share of the pixels one holds with none the other holds a
    // pixel round them (an edge's antialiasing let through), of those either holds (0: the same
    // outline, whatever the shading inside it), and the share of the picture either holds.
    static bool Held(byte[] p, byte[] e, int i, double thr) {
        return System.Math.Abs(p[i] - e[i]) + System.Math.Abs(p[i + 1] - e[i + 1]) + System.Math.Abs(p[i + 2] - e[i + 2]) > thr;
    }
    public static double[] Outline(byte[] empty, byte[] a, byte[] b, int w, int h, int stride, double thr) {
        bool[] ma = new bool[w * h], mb = new bool[w * h];
        for (int y = 0; y < h; ++y) for (int x = 0; x < w; ++x) {
            int i = y * stride + x * 4;
            ma[y * w + x] = Held(a, empty, i, thr); mb[y * w + x] = Held(b, empty, i, thr);
        }
        System.Func<bool[], int, int, bool> near = (m, x, y) => {
            for (int dy = -1; dy <= 1; ++dy) for (int dx = -1; dx <= 1; ++dx) {
                int u = x + dx, v = y + dy;
                if (u >= 0 && v >= 0 && u < w && v < h && m[v * w + u]) return true;
            }
            return false;
        };
        long either = 0, one = 0;
        for (int y = 0; y < h; ++y) for (int x = 0; x < w; ++x) {
            bool ia = ma[y * w + x], ib = mb[y * w + x];
            if (ia || ib) ++either;
            if ((ia && !near(mb, x, y)) || (ib && !near(ma, x, y))) ++one;
        }
        return new double[] { either > 0 ? (double)one / either : 0.0, (double)either / ((double)w * h) };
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
    // Specks: the share of a region's pixels brighter than the mean of the 5 x 5 round them (itself
    // left out) by more than `over` times that mean and by `step` of 255 at least. With `every` > 0
    // the same count on a copy with a speck put in every `every`-th pixel (+`step` + 30 over it):
    // what the count makes of specks that are there.
    public static double Specks(byte[] a, int w, int h, int stride, double x0, double y0, double x1, double y1, double over, double step, int every) {
        int ax = (int)(x0 * w), ay = (int)(y0 * h), bx = (int)(x1 * w), by = (int)(y1 * h);
        int cw = bx - ax, ch = by - ay;
        double[] l = new double[cw * ch];
        for (int y = 0; y < ch; ++y) for (int x = 0; x < cw; ++x) l[y * cw + x] = Luma(a, (ay + y) * stride + (ax + x) * 4);
        if (every > 0) for (int i = every / 2; i < l.Length; i += every) l[i] = System.Math.Min(255.0, l[i] + step + 30.0);
        long n = 0, hits = 0;
        for (int y = 2; y < ch - 2; ++y) for (int x = 2; x < cw - 2; ++x) {
            double sum = 0;
            for (int j = -2; j <= 2; ++j) for (int i = -2; i <= 2; ++i) if (i != 0 || j != 0) sum += l[(y + j) * cw + x + i];
            double m = sum / 24.0, v = l[y * cw + x];
            ++n;
            if (v > m * (1.0 + over) && v > m + step) ++hits;
        }
        return n > 0 ? (double)hits / n : 0.0;
    }
    // The share of the pixels whose brightness is off the one under them by over `thr` (0..255):
    // rows of a picture that do not belong together (holes along a horizon, a row at a time).
    public static double RowJumps(byte[] a, int w, int h, int stride, double x0, double y0, double x1, double y1, double thr) {
        long n = 0, hits = 0;
        for (int y = (int)(y0 * h); y < (int)(y1 * h) - 1 && y < h - 1; ++y) for (int x = (int)(x0 * w); x < (int)(x1 * w); ++x) {
            ++n;
            if (System.Math.Abs(Luma(a, y * stride + x * 4) - Luma(a, (y + 1) * stride + x * 4)) > thr) ++hits;
        }
        return n > 0 ? (double)hits / n : 0.0;
    }
    // The undersides of clouds: a pixel is cloud where the picture differs from the same view
    // without clouds by over thr, and an underside where the pixel under it is not. { underside
    // pixels, the share of them in straight runs of run pixels or more (the edge allowed to
    // wander one row) }: a cloud cut off by a plane shows long straight lines along its bottom.
    // Only rows over yMax (a share of the height): a far cloud's base seen edge on is flat anyway.
    public static double[] FlatBottoms(byte[] a, byte[] clear, int w, int h, int stride, double thr, int run, double yMax) {
        System.Func<int, int, bool> cloud = (x, y) => {
            int i = y * stride + x * 4;
            return System.Math.Max(System.Math.Abs(a[i] - clear[i]), System.Math.Max(System.Math.Abs(a[i + 1] - clear[i + 1]), System.Math.Abs(a[i + 2] - clear[i + 2]))) > thr;
        };
        var under = new bool[w * h];
        long edges = 0, straight = 0;
        int  rows  = System.Math.Min(h - 1, (int)(yMax * h));
        for (int y = 0; y < rows; ++y) for (int x = 0; x < w; ++x) if (cloud(x, y) && !cloud(x, y + 1)) { under[y * w + x] = true; ++edges; }
        for (int y = 0; y < rows - 1; ++y) {
            int x = 0;
            while (x < w) {
                if (!(under[y * w + x] || under[(y + 1) * w + x])) { ++x; continue; }
                int x0 = x;
                while (x < w && (under[y * w + x] || under[(y + 1) * w + x])) ++x;
                if (x - x0 >= run) for (int k = x0; k < x; ++k) if (under[y * w + k]) ++straight;
            }
        }
        return new double[] { edges, edges > 0 ? (double)straight / edges : 0.0 };
    }
    // A float picture (PFM, RGB): { width, height, the floats, rows as written }.
    static float[] Pfm(string path, out int w, out int h) {
        byte[] b = System.IO.File.ReadAllBytes(path);
        int at = 0, lines = 0;
        while (lines < 3) if (b[at++] == (byte)'\n') ++lines;
        string[] size = System.Text.Encoding.ASCII.GetString(b, 0, at).Split('\n')[1].Trim().Split(' ');
        w = int.Parse(size[0]); h = int.Parse(size[1]);
        float[] f = new float[w * h * 3];
        System.Buffer.BlockCopy(b, at, f, 0, f.Length * 4);
        return f;
    }
    // The sky lit with (a panorama, LOCO_SKY_DUMP: the lowest row first) against the sky drawn (the
    // GPU's sky table, SE_ATM_DUMP), every texel over 1 degree up read from the table the way
    // skybox.frag reads it (r: the eye's km from the planet's middle; sx, sz: the sun's bearing).
    // { median of the luma's relative difference, its 95th percentile, mean luma lit with over drawn }.
    public static double[] SkyMatch(string pano, string table, double r, double bottom, double sx, double sz) {
        int pw, ph, tw, th;
        float[] p = Pfm(pano, out pw, out ph), t = Pfm(table, out tw, out th);
        System.Func<double, double, double> lumaAt = (u, v) => {
            double x = u * tw - 0.5, y = v * th - 0.5;
            int x0 = (int)System.Math.Floor(x), y0 = (int)System.Math.Floor(y);
            double fx = x - x0, fy = y - y0, sum = 0.0;
            double[] wt = { 0.2126, 0.7152, 0.0722 };
            for (int j = 0; j < 2; ++j) for (int i = 0; i < 2; ++i) {
                int xi = System.Math.Min(System.Math.Max(x0 + i, 0), tw - 1), yj = System.Math.Min(System.Math.Max(y0 + j, 0), th - 1);
                double a = (i == 1 ? fx : 1.0 - fx) * (j == 1 ? fy : 1.0 - fy);
                for (int c = 0; c < 3; ++c) sum += a * wt[c] * t[(yj * tw + xi) * 3 + c];
            }
            return sum;
        };
        double sl = System.Math.Sqrt(sx * sx + sz * sz); if (sl < 1e-9) { sx = 1; sz = 0; sl = 1; }
        double zha = System.Math.PI - System.Math.Acos(System.Math.Sqrt(System.Math.Max(r * r - bottom * bottom, 0.0)) / r);
        var rel = new System.Collections.Generic.List<double>();
        double lit = 0.0, drawn = 0.0;
        for (int y = 0; y < ph; ++y) {
            double theta = ((y + 0.5) / ph - 0.5) * System.Math.PI;
            if (theta < System.Math.PI / 180.0) continue;
            for (int x = 0; x < pw; ++x) {
                double phi = ((x + 0.5) / pw - 0.5) * 2.0 * System.Math.PI;
                double dx = System.Math.Cos(theta) * System.Math.Cos(phi), dz = System.Math.Cos(theta) * System.Math.Sin(phi), hl = System.Math.Sqrt(dx * dx + dz * dz);
                double lvc = hl > 1e-9 ? (dx * sx + dz * sz) / (hl * sl) : 1.0;
                double a = System.Math.PI / 2.0 - theta;
                double v = (1.0 - System.Math.Sqrt(System.Math.Max(1.0 - a / zha, 0.0))) * 0.5;
                double u = System.Math.Sqrt(System.Math.Min(System.Math.Max(-lvc * 0.5 + 0.5, 0.0), 1.0));
                double d = lumaAt((u * (tw - 1) + 0.5) / tw, (v * (th - 1) + 0.5) / th);
                int i = (y * pw + x) * 3;
                double l = 0.2126 * p[i] + 0.7152 * p[i + 1] + 0.0722 * p[i + 2];
                rel.Add(System.Math.Abs(l - d) / System.Math.Max(d, 1e-6));
                lit += l; drawn += d;
            }
        }
        rel.Sort();
        return new double[] { rel[rel.Count / 2], rel[(int)(rel.Count * 0.95)], lit / System.Math.Max(drawn, 1e-9) };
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
Add-Type -TypeDefinition @"
public static class GiWall {
    static double Smooth(double t) { t = System.Math.Max(0.0, System.Math.Min(1.0, t)); return t * t * (3.0 - 2.0 * t); }
    // The torch's beam as the game draws it (Flashlight.cpp, Profile; FlashlightSettings): a core
    // of 10 degrees at 30, the spill to 30 degrees at 12% of it, its range 28 m, its colour's mean.
    static double Profile(double c) {
        double co = System.Math.Cos(30.0 * System.Math.PI / 180.0), ci = co + (1.0 - co) * 0.45;
        double cc = System.Math.Cos(10.0 * System.Math.PI / 180.0), ch = cc + (1.0 - cc) * 0.45;
        double s = Smooth((c - co) / (ci - co)), u = Smooth((c - cc) / (ch - cc));
        return s * 0.12 + (1.0 - s * 0.12) * u;
    }
    // The light falling on a face at p looking along n from the lab's lone wall (gi_wall: its face
    // at z 0, x 28 to 32, y 0 to 3, albedo 0.7) lit by the torch at 30, 1.5, -3 along +z, the wall
    // summed in 2 cm squares, each sending what the beam gives it by the cosine.
    public static double Fine(double px, double py, double pz, double nx, double ny, double nz) {
        const double cell = 0.02, intensity = 30.0, range = 28.0, colour = (1.0 + 0.94 + 0.84) / 3.0, albedo = 0.7;
        double sum = 0.0;
        for (int i = 0; i < 200; ++i) for (int j = 0; j < 150; ++j) {
            double x = 28.0 + (i + 0.5) * cell, y = (j + 0.5) * cell, z = 0.0;
            double tx = x - 30.0, ty = y - 1.5, tz = z + 3.0, t2 = tx * tx + ty * ty + tz * tz, tl = System.Math.Sqrt(t2);
            double f = t2 / (range * range), win = System.Math.Max(0.0, 1.0 - f * f);
            double lit = intensity * colour * Profile(tz / tl) * (tz / tl) * win * win / t2;  // on the wall, its normal -z
            double wx = x - px, wy = y - py, wz = z - pz, d2 = wx * wx + wy * wy + wz * wz, d = System.Math.Sqrt(d2);
            double cin = (nx * wx + ny * wy + nz * wz) / d, cout = wz / d;  // (the wall faces -z: out = -n . -w)
            if (cin <= 0.0 || cout <= 0.0) continue;
            sum += albedo * lit / System.Math.PI * cin * cout / d2 * cell * cell;
        }
        return sum;
    }
}
"@

$script:passed = 0; $script:failed = 0; $script:shots = @{}
# Switches every picture of a section is taken with (unless it sets them itself).
$script:pinned = @{}
$all = "LOCO_DUST", "LOCO_AUTOEXPOSURE", "LOCO_CONTACT", "LOCO_BOUNCE", "LOCO_SSGI", "LOCO_SSR_BLUR", "LOCO_DECALS", "LOCO_GLASS", "LOCO_SKIN", "LOCO_DOF", "LOCO_MOTION_BLUR", "LOCO_CLUSTERS", "LOCO_SPIN", "LOCO_NIGHT_VISION", "LOCO_WALK_AT", "LOCO_SUN_MAP", "LOCO_CASCADE_CULL", "LOCO_GROUND_LAYERS", "LOCO_GROUND_DEBUG", "LOCO_GROUND_HARD", "LOCO_NATURE_DIR", "LOCO_WIND", "LOCO_OCEAN", "LOCO_PREPASS", "LOCO_SHADOW_LOD", "LOCO_TRAIL_LEVEL", "LOCO_COVER", "LOCO_COVER_IMPOSTORS", "LOCO_LOD_TIMED", "LOCO_AIR_KEEP", "LOCO_IMPOSTORS", "LOCO_IMPOSTOR_DEPTH", "LOCO_SHADOW_CARD", "LOCO_DEPTH_REUSE", "LOCO_FRUSTUM", "LOCO_FRAME_MS", "LOCO_WORLD_GI", "LOCO_RECORD", "LOCO_FLASHLIGHT", "LOCO_TORCH_BOUNCE", "LOCO_TORCH_FIX", "LOCO_TORCH_SWING", "LOCO_TORCH_FEEDBACK", "LOCO_CLUSTER_LOD", "LOCO_CLUSTER_PIXELS", "SE_CLUSTERS", "SE_CLUSTER_CAPACITY", "SE_AUTO_CLUSTERS", "SE_AUTO_CLUSTER_MIN", "SE_CLUSTER_VIEW", "SE_SKINNED_CLUSTERS", "LOCO_CROWD", "LOCO_CROWD_SHARE", "LOCO_CROWD_RATE", "LOCO_CROWD_TIME", "LOCO_AO", "LOCO_PHYSICAL_SKY", "LOCO_DAY_CYCLE", "LOCO_HOUR", "LOCO_DAY_MINUTES", "LOCO_CLOUDS"

# One picture of a view with these switches (kept: asked for again, it is not drawn again).
# (Each switch removed, not set empty: PowerShell 7.7 keeps an empty variable, and the game reads
# an empty LOCO_PREPASS as 0, the pre-pass off in every picture.)
# With $next (seconds): a second picture that much later in the same run, as .NextPx.
function Shot([string]$view, [hashtable]$with = @{}, [string]$seconds = "4", [string]$next = "") {
    if ($script:pinned.Count -gt 0) {
        $with = $with.Clone()
        foreach ($k in $script:pinned.Keys) { if (-not $with.ContainsKey($k)) { $with[$k] = $script:pinned[$k] } }
    }
    $key = $view + "|" + (($with.Keys | Sort-Object | ForEach-Object { "$_=$($with[$_])" }) -join ",") + "|" + $seconds + "|" + $next
    if ($script:shots.ContainsKey($key)) { return $script:shots[$key] }
    foreach ($v in $all) { Remove-Item "env:$v" -ErrorAction SilentlyContinue }
    $env:LOCO_DUST = "0"; $env:LOCO_AUTOEXPOSURE = "0"; $env:LOCO_NIGHT_VISION = "0"  # (the goggles' grain is random too)
    foreach ($k in $with.Keys) { Set-Item "env:$k" $with[$k] }
    $dir  = Join-Path $Out ("s{0:D2}" -f $script:shots.Count)
    # A run someone pressed keys in (F9, walking the player off) is taken again, twice at most.
    for ($try = 0; $try -lt 3; ++$try) {
        $line = & "$PSScriptRoot\scene.ps1" -Only "^$view`$" -Out $dir -Scale 2 -Seconds $seconds -NoNightVision -Next $next -BuildDir $BuildDir | ForEach-Object { "$_" }
        if (-not ($line -match 'keys pressed by hand')) { break }
        Write-Host "##        ($view taken again: keys were pressed in its window)"  # (Write-Host: what Shot returns is the shot alone)
    }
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
        # (The GPU's own time: the whole frame on the Vulkan backend, and the moving light's probes.)
        GpuMs   = if ($all1 -match 'vk frame: gpu avg ([\d\.]+) ms') { [double]$Matches[1] } else { 0.0 }
        GiMs    = if ($all1 -match "moving light's probes ([\d\.]+)") { [double]$Matches[1] } else { 0.0 }
        SunLine = if ($all1 -match '(casters \d+, left out \d+, wide map \d)') { $Matches[1] } else { "" }
        # (Plants changing level or to their picture at the last count, and summed over every frame.)
        Handing = if ($all1 -match '(\d+) handing over \((\d+) so far\)') { [int]$Matches[1] } else { -1 }
        Handed  = if ($all1 -match '(\d+) handing over \((\d+) so far\)') { [long]$Matches[2] } else { -1 }
        # (The scene pass's draws a frame: what was submitted to it, what of that was off the screen.)
        Objects   = if ($all1 -match 'objects (\d+), off screen (\d+)') { [int]$Matches[1] } else { -1 }
        OffScreen = if ($all1 -match 'objects (\d+), off screen (\d+)') { [int]$Matches[2] } else { -1 }
        # (Cluster geometry: the GPU's camera list, its triangles, the whole of every copy's; the
        # shadows' list; the camera's list as the CPU works it out; whether a list ran out of room.)
        Clu     = if ($all1 -match 'clusters: copies (\d+), drawn (\d+) clusters (\d+) triangles of (\d+), shadows (\d+) clusters (\d+) triangles, cpu (\d+) clusters (\d+) triangles(, OVERFLOW)?') {
                      [pscustomobject]@{ Copies = [long]$Matches[1]; Clusters = [long]$Matches[2]; Triangles = [long]$Matches[3]; Full = [long]$Matches[4]
                          ShadowClusters = [long]$Matches[5]; ShadowTriangles = [long]$Matches[6]; CpuClusters = [long]$Matches[7]; CpuTriangles = [long]$Matches[8]
                          Overflow = [bool]$Matches[9] } } else { $null }
        # (Every static mesh as cluster geometry: made, refused, and the last frame's copies placed.)
        Auto    = if ($all1 -match 'auto clusters: ready (\d+) \((\d+) triangles, (\d+) meshes in the renderer\), building (\d+), refused (\d+).*?placed (\d+), declined (\d+), skinned made (\d+) placed (\d+), bones (\d+)') {
                      [pscustomobject]@{ Ready = [long]$Matches[1]; Triangles = [long]$Matches[2]; Meshes = [long]$Matches[3]; Building = [long]$Matches[4]
                          Refused = [long]$Matches[5]; Placed = [long]$Matches[6]; Declined = [long]$Matches[7]; SkinnedMade = [long]$Matches[8]; SkinnedPlaced = [long]$Matches[9]; Bones = [long]$Matches[10] } } else { $null }
        # (The crowd's lab: its figures, what posing them cost the CPU a frame, its bank of poses.)
        Crowd   = if ($all1 -match 'crowd: (\d+) figures, \d+ models, posed in ([\d\.]+) ms a frame, (poses shared: (\d+) in the bank|each posed by itself)') {
                      [pscustomobject]@{ Figures = [long]$Matches[1]; PoseMs = [double]$Matches[2]; Bank = if ($Matches[4]) { [long]$Matches[4] } else { 0 } } } else { $null }
        Errors  = @($bad)
        Readings = @{}
        NextReadings = @{}   # the same in the second picture ($next)
        Torch    = @{}       # the torch's bounced light summed by the game at the readings that say how they face (R, G, B: light falling)
        Sun      = $null }
    # The level's reading points in the first picture (the lab's rooms): radiance before the post
    # (R, G, B), the screen-space occlusion (Ao) and its grain (Noise), the depth buffer short of the
    # point (Gap, m).
    foreach ($l in $line) {
        if ($l -match 'reading 0 (\S+) ([-\d\.eE+]+) ([-\d\.eE+]+) ([-\d\.eE+]+) ao ([-\d\.]+) noise ([-\d\.]+) gap ([-\d\.]+) px \S+ \S+( hidden)?') {
            $shot.Readings[$Matches[1]] = [pscustomobject]@{ R = [double]$Matches[2]; G = [double]$Matches[3]; B = [double]$Matches[4]
                Ao = [double]$Matches[5]; Noise = [double]$Matches[6]; Gap = [double]$Matches[7]; Hidden = [bool]$Matches[8] }
        }
        if ($l -match 'reading 1 (\S+) ([-\d\.eE+]+) ([-\d\.eE+]+) ([-\d\.eE+]+) ao ([-\d\.]+) noise ([-\d\.]+) gap ([-\d\.]+) px \S+ \S+( hidden)?') {
            $shot.NextReadings[$Matches[1]] = [pscustomobject]@{ R = [double]$Matches[2]; G = [double]$Matches[3]; B = [double]$Matches[4]; Hidden = [bool]$Matches[8] }
        }
        if ($l -match 'torch 0 (\S+) ([-\d\.eE+]+) ([-\d\.eE+]+) ([-\d\.eE+]+)\s*$') {
            $shot.Torch[$Matches[1]] = [pscustomobject]@{ R = [double]$Matches[2]; G = [double]$Matches[3]; B = [double]$Matches[4] }
        }
        # The sun as the frame drew it: the way its light goes, and colour x intensity.
        if ($l -match 'sun 0 dir (\S+) (\S+) (\S+) light (\S+) (\S+) (\S+)') {
            $shot.Sun = [pscustomobject]@{ Dir = @([double]$Matches[1], [double]$Matches[2], [double]$Matches[3])
                Light = @([double]$Matches[4], [double]$Matches[5], [double]$Matches[6]) }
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
function Outline($empty, $a, $b, $thr) { [Img]::Outline($empty.Px, $a.Px, $b.Px, $a.W, $a.H, $a.Stride, $thr) }
function Sharp($a, $region, $acrossOnly = $false) { [Img]::Sharp($a.Px, $a.W, $a.H, $a.Stride, $region[0], $region[1], $region[2], $region[3], $acrossOnly) }
function Share($a, $region, $kind) { [Img]::Share($a.Px, $a.W, $a.H, $a.Stride, $region[0], $region[1], $region[2], $region[3], $kind) }
function Mean($a, $region) { [Img]::Mean($a.Px, $a.W, $a.H, $a.Stride, $region[0], $region[1], $region[2], $region[3]) }
function Specks($a, $region, $every = 0) { [Img]::Specks($a.Px, $a.W, $a.H, $a.Stride, $region[0], $region[1], $region[2], $region[3], 0.5, 6.0, $every) }
function RowJumps($a, $region) { [Img]::RowJumps($a.Px, $a.W, $a.H, $a.Stride, $region[0], $region[1], $region[2], $region[3], 25.0) }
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

# The engine's direct-light model, written out again (shading_standard.glsl, point_lights.glsl):
# Burley's diffuse and a GGX highlight, times Kulla and Conty's compensation for the light the
# single scatter loses, times the cosine. What one unit of light from $l gives a point facing $n
# seen from $v (unit vectors), for albedo $rho (one channel), $metal, roughness $rough (the
# material's, perceptual); $alpha, when given, is the lobe's own (a lamp widens it by its size).
function Dot3($a, $b) { $a[0] * $b[0] + $a[1] * $b[1] + $a[2] * $b[2] }
function Unit3($a) { $n = [math]::Sqrt((Dot3 $a $a)); @(($a[0] / $n), ($a[1] / $n), ($a[2] / $n)) }
function Karis([double]$NoV, [double]$rough) {
    $r = @((-1.0 * $rough + 1.0), (-0.0275 * $rough + 0.0425), (-0.572 * $rough + 1.04), (0.022 * $rough - 0.04))
    $a004 = [math]::Min($r[0] * $r[0], [math]::Pow(2.0, -9.28 * $NoV)) * $r[0] + $r[1]
    @((-1.04 * $a004 + $r[2]), (1.04 * $a004 + $r[3]))
}
function Direct($n, $l, $v, [double]$rho, [double]$metal, [double]$rough, [double]$alpha = -1.0, [switch]$Lambert, [switch]$OldEnergy, [switch]$Capped) {
    $NoL = [math]::Max((Dot3 $n $l), 0.0)
    if ($NoL -le 0.0) { return 0.0 }
    $NoV = [math]::Max((Dot3 $n $v), 1e-4)
    $h = Unit3 @(($l[0] + $v[0]), ($l[1] + $v[1]), ($l[2] + $v[2]))
    $NoH = [math]::Min([math]::Max((Dot3 $n $h), 0.0), 1.0); $LoH = [math]::Max((Dot3 $l $h), 1e-4)
    $a = if ($alpha -ge 0.0) { $alpha } else { [math]::Max($rough * $rough, 0.045) }
    $a2 = $a * $a
    $D = $a2 / ([math]::PI * [math]::Pow(1.0 - $NoH * $NoH + $NoH * $NoH * $a2, 2.0))
    $Vis = 0.5 / ($NoL * [math]::Sqrt($NoV * $NoV * (1.0 - $a2) + $a2) + $NoV * [math]::Sqrt($NoL * $NoL * (1.0 - $a2) + $a2))
    $f0 = 0.04 * (1.0 - $metal) + $rho * $metal
    $F = $f0 + (1.0 - $f0) * [math]::Pow(1.0 - $LoH, 5.0)
    $dfg = Karis $NoV $rough
    $E = if ($OldEnergy) { $dfg[1] } else { $dfg[0] + $dfg[1] }
    $comp = [math]::Min([math]::Max(1.0 + $f0 * (1.0 / [math]::Max($E, 0.1) - 1.0), 1.0), 2.0)
    $f90 = 0.5 + 2.0 * $a * $LoH * $LoH
    $burley = if ($Lambert) { 1.0 } else { (1.0 + ($f90 - 1.0) * [math]::Pow(1.0 - $NoL, 5.0)) * (1.0 + ($f90 - 1.0) * [math]::Pow(1.0 - $NoV, 5.0)) }
    $spec = $D * $Vis * $F
    if ($Capped) { $spec = [math]::Min($spec, 1.0) }  # (the test level's look cuts the peak: SetPhysicalShading)
    ((1.0 - $metal) * $rho * $burley / [math]::PI + $spec * $comp) * $NoL
}
# The lab's rooms are placed from one corner (scene.ps1's $labrow): points here are from there.
# They are measured as the finished places are lit (LOCO_PHYSICAL=1: no highlight's peak cut),
# the world volume off (its probes are a light of their own).
function LabShot([string]$view, [hashtable]$more = @{}) {
    $with = @{ LOCO_FRAME_MS = "16.7-16.7"; LOCO_WORLD_GI = "0"; LOCO_PHYSICAL = "1" }
    foreach ($k in $more.Keys) { $with[$k] = $more[$k] }
    $s = Shot $view $with
    foreach ($k in $with.Keys) { Remove-Item "env:$k" -ErrorAction SilentlyContinue }
    $s
}
function Mine($s, [string]$prefix) { @($s.Readings.Keys | Where-Object { $_ -match "^$prefix" -and -not $s.Readings[$_].Hidden }) }

if (Wanted "lab_calib") {
    "## --- the calibration boards (docs/lab_pbr.md): a ColorChecker's 24 albedos, matt, under the sun alone and under an even sky of 1 alone"
    # (The checker's linear albedos, as Level.cpp's AddLabCalib lays them.)
    $checker = @(@(0.171, 0.084, 0.058), @(0.539, 0.305, 0.223), @(0.122, 0.195, 0.337), @(0.095, 0.150, 0.056), @(0.235, 0.216, 0.440), @(0.136, 0.509, 0.402),
        @(0.672, 0.209, 0.025), @(0.080, 0.105, 0.381), @(0.533, 0.102, 0.125), @(0.112, 0.045, 0.150), @(0.337, 0.503, 0.051), @(0.745, 0.366, 0.027),
        @(0.040, 0.047, 0.305), @(0.061, 0.296, 0.067), @(0.429, 0.037, 0.045), @(0.799, 0.571, 0.014), @(0.497, 0.093, 0.301), @(0.002, 0.235, 0.356),
        @(0.896, 0.896, 0.896), @(0.578, 0.578, 0.578), @(0.352, 0.352, 0.352), @(0.195, 0.195, 0.195), @(0.091, 0.091, 0.091), @(0.034, 0.034, 0.034))
    # A straight line through the six greys of a board, one channel: radiance = k x albedo + s.
    function Fit($s, [string]$tag, [int]$c) {
        $xs = @(); $ys = @()
        for ($i = 19; $i -le 24; ++$i) {
            $r = $s.Readings[("cc_{0}_{1:D2}" -f $tag, $i)]
            $xs += $checker[$i - 1][$c]; $ys += @($r.R, $r.G, $r.B)[$c]
        }
        $mx = ($xs | Measure-Object -Average).Average; $my = ($ys | Measure-Object -Average).Average
        $sxy = 0.0; $sxx = 0.0
        for ($j = 0; $j -lt 6; ++$j) { $sxy += ($xs[$j] - $mx) * ($ys[$j] - $my); $sxx += ($xs[$j] - $mx) * ($xs[$j] - $mx) }
        $k = $sxy / $sxx
        @($k, ($my - $k * $mx))
    }
    # The sun board: each patch against the engine's model for the sun's light and way and the eye
    # (scene.ps1's calib_sun: eye 1.75 m up, 0.75 m south of the board's middle).
    $sun = LabShot "calib_sun"
    NoErrors $sun "calib_sun"
    $seen = Mine $sun "cc_sun_"
    Check "sun board: patches on the screen (of 24)" $seen.Count ">=" 24
    if ($seen.Count -ge 24 -and $sun.Sun) {
        $l = Unit3 @((-$sun.Sun.Dir[0]), (-$sun.Sun.Dir[1]), (-$sun.Sun.Dir[2]))
        $grey = 0.0; $colour = 0.0; $worst = ""
        for ($i = 1; $i -le 24; ++$i) {
            $x = -0.30 + 0.12 * (($i - 1) % 6); $z = -0.18 + 0.12 * [math]::Floor(($i - 1) / 6)
            $v = Unit3 @((0.0 - $x), (1.75 - 0.81), (0.75 - $z))
            $r = $sun.Readings[("cc_sun_{0:D2}" -f $i)]
            for ($c = 0; $c -lt 3; ++$c) {
                $want = $sun.Sun.Light[$c] * (Direct @(0.0, 1.0, 0.0) $l $v $checker[$i - 1][$c] 0.0 1.0)
                $got = @($r.R, $r.G, $r.B)[$c]
                $off = ($got - $want) / [math]::Max($want, 0.2 * $sun.Sun.Light[$c] * $l[1] / [math]::PI)  # (dark ones: against a fifth of white)
                if ($i -ge 19) { $grey = [math]::Max($grey, [math]::Abs($off)) }
                elseif ([math]::Abs($off) -gt $colour) { $colour = [math]::Abs($off); $worst = "patch $i, channel $c" }
            }
        }
        $fit = Fit $sun "sun" 0
        "##        sun: light {0:N3} {1:N3} {2:N3}, height's cosine {3:N4}; greys' line (red): {4:N4} x albedo + {5:N4} (Lambert alone: {6:N4} x albedo)" -f $sun.Sun.Light[0], $sun.Sun.Light[1], $sun.Sun.Light[2], $l[1], $fit[0], $fit[1], ($sun.Sun.Light[0] * $l[1] / [math]::PI)
        Check "sun board, the greys against the model (worst off, all channels)" ($grey * $pct) "<=" 1.0 "%"
        Check "... the colours against the model (worst off: $worst)" ($colour * $pct) "<=" 2.0 "%"
    }
    # The sky board: an even sky of 1 lights a matt patch to its albedo; what the highlight takes
    # off the diffuse it gives back (white furnace: albedo 1 reads 1).
    $sky = LabShot "calib_sky"
    NoErrors $sky "calib_sky"
    $seen = Mine $sky "cc_sky_"
    Check "sky board: patches on the screen (of 24)" $seen.Count ">=" 24
    if ($seen.Count -ge 24) {
        $fits = @(0, 1, 2 | ForEach-Object { , (Fit $sky "sky" $_) })
        "##        sky: greys' line {0:N4} x albedo + {1:N4} (red), {2:N4} + {3:N4} (green), {4:N4} + {5:N4} (blue)" -f $fits[0][0], $fits[0][1], $fits[1][0], $fits[1][1], $fits[2][0], $fits[2][1]
        $furnace = 0.0; $tint = 0.0; $colour = 0.0; $worst = ""
        foreach ($f in $fits) { $furnace = [math]::Max($furnace, [math]::Abs($f[0] + $f[1] - 1.0)) }
        for ($i = 1; $i -le 24; ++$i) {
            $r = $sky.Readings[("cc_sky_{0:D2}" -f $i)]
            if ($i -ge 19) { $tint = [math]::Max($tint, ([math]::Max($r.R, [math]::Max($r.G, $r.B)) - [math]::Min($r.R, [math]::Min($r.G, $r.B))) / $r.G); continue }
            for ($c = 0; $c -lt 3; ++$c) {
                $want = $fits[$c][0] * $checker[$i - 1][$c] + $fits[$c][1]
                $off = [math]::Abs(@($r.R, $r.G, $r.B)[$c] - $want) / [math]::Max($want, 0.2)  # (dark ones: against a fifth of white)
                if ($off -gt $colour) { $colour = $off; $worst = "patch $i, channel $c" }
            }
        }
        Check "sky board: a white patch reads the sky (the greys' line at albedo 1, off)" $furnace "<=" 0.01
        Check "... the diffuse's share, at least (what the highlight takes off it)" (($fits | ForEach-Object { $_[0] } | Measure-Object -Minimum).Minimum) ">=" 0.95
        Check "... greys grey under a white sky (channels' spread over green)" ($tint * $pct) "<=" 0.5 "%"
        Check "... the colours on the greys' line (worst off: $worst)" ($colour * $pct) "<=" 2.0 "%"
    }
}

if (Wanted "lab_lamp") {
    "## --- the lamp ruler (docs/lab_pbr.md): one lamp, intensity 1, 1 m over a grey strip (albedo 0.5) and three cards facing it, in the dark"
    # The room's corner is at $labrow + (80, 0, 0); the lamp 1 m over it. Eyes as scene.ps1 has them.
    $lamp = @(0.0, 1.0, 0.0)
    function LampPoint([double[]]$p, [double[]]$n, [double[]]$eye, [double]$rho, [double]$metal, [double]$rough, [switch]$OldEnergy, [switch]$Capped) {
        $to = @(($lamp[0] - $p[0]), ($lamp[1] - $p[1]), ($lamp[2] - $p[2])); $d2 = Dot3 $to $to
        $alpha = [math]::Min([math]::Max($rough * $rough, 0.045) + 0.03 / [math]::Sqrt([math]::Max($d2, 0.01)), 1.0)  # (the lamp's size)
        $window = [math]::Pow([math]::Max(1.0 - [math]::Pow($d2 / 1600.0, 2.0), 0.0), 2.0)
        $v = Unit3 @(($eye[0] - $p[0]), ($eye[1] - $p[1]), ($eye[2] - $p[2]))
        $window / [math]::Max($d2, 0.04) * (Direct $n (Unit3 $to) $v $rho $metal $rough $alpha -OldEnergy:$OldEnergy -Capped:$Capped)
    }
    $floor = LabShot "lamp_floor"
    NoErrors $floor "lamp_floor"
    $seen = Mine $floor "lamp_(floor|metal)"
    Check "lamp_floor: its readings on the screen (of 7)" $seen.Count ">=" 7
    $near = 0.0; $far = 0.0
    foreach ($k in ($seen | Where-Object { $_ -match 'floor' } | Sort-Object { [int]($_ -replace '\D', '') })) {
        $x = [double]($k -replace '\D', '') / 10.0
        $want = LampPoint @($x, 0.0, 0.0) @(0.0, 1.0, 0.0) @(4.0, 4.5, 4.5) 0.5 0.0 1.0
        $lambert = 0.5 / [math]::PI * [math]::Pow(1.0 + $x * $x, -1.5)
        $off = $floor.Readings[$k].R / $want - 1.0
        "##        {0,-16} {1:N5} (model {2:N5}, off {3:+0.0;-0.0} %; Lambert alone, no highlight {4:N5})" -f $k, $floor.Readings[$k].R, $want, ($off * $pct), $lambert
        if ($x -le 2.0) { $near = [math]::Max($near, [math]::Abs($off)) } else { $far = [math]::Max($far, [math]::Abs($off)) }
    }
    Check "strip up to 2 m out against the model (worst off)" ($near * $pct) "<=" 1.0 "%"
    Check "... at 4 and 8 m out, light near grazing (Burley's rise there, worst off)" ($far * $pct) "<=" 4.0 "%"
    if ($floor.Readings.ContainsKey("lamp_metal") -and -not $floor.Readings["lamp_metal"].Hidden) {
        $want = LampPoint @(0.5, 0.0, 0.6) @(0.0, 1.0, 0.0) @(4.0, 4.5, 4.5) 0.9 1.0 0.5
        $old = LampPoint @(0.5, 0.0, 0.6) @(0.0, 1.0, 0.0) @(4.0, 4.5, 4.5) 0.9 1.0 0.5 -OldEnergy
        "##        lamp_metal       {0:N4} (model {1:N4}; with the energy taken from the fit's bias alone, as it was: {2:N4})" -f $floor.Readings["lamp_metal"].R, $want, $old
        Check "metal plate's highlight against the model (off)" ([math]::Abs($floor.Readings["lamp_metal"].R / $want - 1.0) * $pct) "<=" 3.0 "%"
        # The test level's own look: the peak cut where D x V x F passes 1.
        $cut = LabShot "lamp_floor" @{ LOCO_PHYSICAL = "0" }
        $wantCut = LampPoint @(0.5, 0.0, 0.6) @(0.0, 1.0, 0.0) @(4.0, 4.5, 4.5) 0.9 1.0 0.5 -Capped
        "##        lamp_metal, the test level's look: {0:N4} (model with the peak cut {1:N4})" -f $cut.Readings["lamp_metal"].R, $wantCut
        Check "... in the test level's look, the cut where it says (off)" ([math]::Abs($cut.Readings["lamp_metal"].R / $wantCut - 1.0) * $pct) "<=" 3.0 "%"
    }
    # The cards face the lamp: the light falls as 1 / d², whatever the BRDF does with the angles.
    $cards = LabShot "lamp_cards"
    NoErrors $cards "lamp_cards"
    $seen = Mine $cards "lamp_card_"
    Check "lamp_cards: its readings on the screen (of 3)" $seen.Count ">=" 3
    $worst = 0.0
    $at = @{ lamp_card_1 = @(-1.0, -0.5); lamp_card_2 = @(-2.0, 0.0); lamp_card_3 = @(-4.0, 0.5) }
    foreach ($k in ($seen | Sort-Object)) {
        $c = $at[$k]; $n = Unit3 @((-$c[0]), 0.0, (-$c[1]))
        $p = @(($c[0] + 0.005 * $n[0]), 1.0, ($c[1] + 0.005 * $n[2]))
        $want = LampPoint $p $n @(0.6, 1.6, 2.6) 0.5 0.0 1.0
        $off = $cards.Readings[$k].R / $want - 1.0
        "##        {0,-16} {1:N5} (model {2:N5}, off {3:+0.0;-0.0} %, at {4:N2} m)" -f $k, $cards.Readings[$k].R, $want, ($off * $pct), [math]::Sqrt($c[0] * $c[0] + $c[1] * $c[1])
        $worst = [math]::Max($worst, [math]::Abs($off))
    }
    Check "cards at 1.1, 2 and 4 m against the model (inverse square; worst off)" ($worst * $pct) "<=" 1.0 "%"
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
if (Wanted "clouds_horizon") {
    "## --- the sky's clouds down to the horizon (the edited map's layer, from eye height, 6 degrees up)"
    # A ray looked along low crossed only the first few kilometres of the layer before its steps ran
    # out: a row of pixels that went through a gap showed the sky beside one that met cloud (6.4% of
    # the band over the horizon jumped by over 25 from one row to the next). And far clouds made to
    # let the picture behind them through let the stars through.
    $band = @(0.0, 0.49, 1.0, 0.6); $over = @(0.0, 0.0, 1.0, 0.48)
    $still = @{ LOCO_PHYSICAL_SKY = "1"; LOCO_DAY_CYCLE = "1"; LOCO_DAY_MINUTES = "100000" }
    $photo = Shot "sky_horizon"
    NoErrors $photo "clouds_horizon"
    Check "photographed sky: the band over the horizon, rows jumping (%)" ((RowJumps $photo $band) * $pct) "<=" 2.0
    $w = $still.Clone(); $w["LOCO_HOUR"] = "12"; $noon = Shot "sky_horizon" $w
    Check "physical sky at noon: the same (%)" ((RowJumps $noon $band) * $pct) "<=" 0.5
    $w = $still.Clone(); $w["LOCO_HOUR"] = "0"; $night = Shot "sky_horizon" $w
    $w["LOCO_CLOUDS"] = "0"; $clear = Shot "sky_horizon" $w
    Check "midnight: the same (%)" ((RowJumps $night $band) * $pct) "<=" 0.5
    $seen = Specks $night $over; $starsClear = Specks $clear $over
    "##        stars over the horizon: {0:N5} of the pixels with the clouds, {1:N5} without" -f $seen, $starsClear
    Check "midnight: stars seen with the clouds, against a clear sky (share)" ($seen / [Math]::Max($starsClear, 1e-9)) "<=" 0.6
}
if (Wanted "cloud_base") {
    "## --- the undersides of the sky's clouds (the water lab's sky from just over the sea, 6 degrees up)"
    # Every cloud's density started at the layer's one base height: each was sliced flat at the same
    # height, long straight lines along their bottoms (0.29 of the underside in straight runs of
    # 24 px). Now the base varies from cloud to cloud and hangs in lobes under each (0.095).
    # Counted only over 6 degrees up (the upper half of the picture): with the near air laid over
    # the clouds as over the sky, the far ones now show in the haze over the horizon, their bases
    # seen edge on and flat as a real cloud's are from afar (0.21 to 0.28 with them counted).
    # Over 6 degrees: the base sliced flat 0.285, as now 0.165.
    $up = Shot "sea_sky"
    NoErrors $up "cloud_base"
    $clear = Shot "sea_sky" @{ LOCO_CLOUDS = "0" }
    $fb = [Img]::FlatBottoms($up.Px, $clear.Px, $up.W, $up.H, $up.Stride, 10.0, 24, 0.5)
    "##        cloud undersides: {0} pixels, {1:N3} of them in straight runs of 24 px" -f $fb[0], $fb[1]
    Check "cloud undersides seen (pixels)" $fb[0] ">=" 300
    Check "... in straight runs of 24 px (share)" $fb[1] "<=" 0.22
    "##        cost: the clouds {0:N2} ms ({1:N2} with, {2:N2} without)" -f ($up.Ms - $clear.Ms), $up.Ms, $clear.Ms
}
if (Wanted "ibl_air") {
    "## --- the sky the world is lit with against the sky drawn (water lab, the day's clock held)"
    # The sky the light maps were made from was the CPU's own single-scattering sky while the GPU's
    # air drew another: 0.07 of a texel's light off at noon (median), ten times as bright at sunset
    # and 1.8 times at night (LOCO_IBL_AIR=0 still makes it). Now it is read from the same air
    # (AtmosphereModel): 0.0002 at noon, sunset and night.
    foreach ($h in @("12", "18", "22")) {
        $dir = Join-Path $Out "ibl_air_$h"
        New-Item -ItemType Directory -Force $dir | Out-Null
        Get-ChildItem $dir -File | Remove-Item -Force
        $w = @{ LOCO_PHYSICAL_SKY = "1"; LOCO_DAY_CYCLE = "1"; LOCO_DAY_MINUTES = "100000"; LOCO_HOUR = $h; SE_ATM_DUMP = $dir; LOCO_SKY_DUMP = $dir }
        $shot = Shot "sea_sky" $w "8"
        NoErrors $shot "ibl_air"
        $inp = @{}; foreach ($l in Get-Content (Join-Path $dir "atm_inputs.txt")) { $k, $v = $l -split " ", 2; $inp[$k] = @($v -split " " | ForEach-Object { [double]$_ }) }
        $sun = @((Get-Content (Join-Path $dir "sky_ibl.txt"))[0] -split " " | Select-Object -Skip 1 | ForEach-Object { [double]$_ })
        $m = [Img]::SkyMatch((Join-Path $dir "sky_ibl.pfm"), (Join-Path $dir "atm_skyview.pfm"), $inp["cameraR"][0], 6360.0, $sun[0], $sun[2])
        "##        {0}:00: light off the drawn sky's, median {1:N4}, 95% {2:N4}; mean lit with / drawn {3:N4}" -f $h, $m[0], $m[1], $m[2]
        Check "$h`:00: the sky lit with against the sky drawn, median (relative)" $m[0] "<=" 0.01
        Check "$h`:00: ... 95th percentile (relative)" $m[1] "<=" 0.03
    }
}
if (Wanted "cloud_fade") {
    "## --- far clouds fade into the sky drawn behind them (the water lab's sky: clouds faded out at once, against none)"
    # The near air was laid over the sky and not over the clouds drawn after it, which fade to the
    # sky's own colour: at night each far cloud stood out as a flat light patch over darker gaps,
    # a row of cut-outs along the horizon. With the near air over both: 0.001 of the sky's pixels
    # off by over 6 codes at 22:00, 0 at noon; as it was (LOCO_ATMOSPHERE=0 still is): 0.094 and 0.049.
    foreach ($h in @("12", "22")) {
        $w = @{ LOCO_PHYSICAL_SKY = "1"; LOCO_DAY_CYCLE = "1"; LOCO_DAY_MINUTES = "100000"; LOCO_HOUR = $h }
        $c = $w.Clone(); $c["LOCO_CLOUD_FADE"] = "0.001"; $faded = Shot "sea_sky" $c
        NoErrors $faded "cloud_fade"
        $c = $w.Clone(); $c["LOCO_CLOUDS"] = "0"; $clear = Shot "sea_sky" $c
        $d = Changed $faded $clear @(0.0, 0.0, 1.0, 0.57) 6
        "##        {0}:00, faded clouds against none: {1:N4} darker, {2:N4} brighter (means {3:N1} and {4:N1})" -f $h, $d[0], $d[1], $d[2], $d[3]
        Check "$h`:00: sky pixels off the cloudless sky by over 6 codes (share)" ($d[0] + $d[1]) "<=" 0.01
    }
}
if (Wanted "sky_swap") {
    "## --- the sky made again as the sun moves (the day's clock at 6 minutes a day: a new sky every third of a second)"
    # Each sky that came in left the state its maps were drawn with behind (the viewport at a mip's
    # size): the next frame was drawn into a corner and the rest was black, 74 of 368 frames.
    $dir = Join-Path $Out "sky_swap"
    New-Item -ItemType Directory -Force $dir | Out-Null
    Get-ChildItem $dir -Filter *.png | Remove-Item -Force
    $set = @{ LOCO_LEVEL = "scene:maps/test/scene.json"; LOCO_UI = "0"; LOCO_HUD = "0"; LOCO_NIGHT_VISION = "0"; LOCO_DUST = "0"
        LOCO_CAMERA = "look:0,1.7,0,0,12.3,-100"; LOCO_CAPTURE = "$dir\"; LOCO_CAPTURE_EVERY = "1"; LOCO_CAPTURE_SCALE = "8"; LOCO_QUIT_AT = "7"
        LOCO_PHYSICAL_SKY = "1"; LOCO_DAY_CYCLE = "1"; LOCO_HOUR = "17.4"; LOCO_DAY_MINUTES = "6" }
    foreach ($k in $set.Keys) { Set-Item "env:$k" $set[$k] }
    Push-Location "$BuildDir\run"
    try { $log = & "$BuildDir\RelWithDebInfo\loco_lab.exe" 2>&1 | ForEach-Object { "$_" } } finally { Pop-Location }
    foreach ($k in $set.Keys) { Remove-Item "env:$k" -ErrorAction SilentlyContinue }
    $made = if (($log -join " ") -match '## sky: (\d+) made in all') { [int]$Matches[1] } else { 0 }
    $luma = @(Get-ChildItem $dir -Filter frame_*.png | Sort-Object Name | ForEach-Object { $p = Pixels $_.FullName; (Mean $p $whole)[3] })
    $blinks = 0
    for ($i = 1; $i -lt $luma.Count - 1; ++$i) {
        if ($luma[$i] -lt 0.5 * [Math]::Min($luma[$i - 1], $luma[$i + 1])) { ++$blinks }
    }
    "##        {0} frames, {1} skies made" -f $luma.Count, $made
    Check "skies made while it ran (the clock moved the sun)" $made ">=" 10
    Check "frames darker than half of both neighbours" $blinks "<=" 0
    # Each new sky's maps were made in one frame (thousands of samples a texel, new textures each
    # time): the frames round it ran 10.6 ms against 5.2 (p90 18.8 against 6.9). Now a piece a frame.
    if (($log -join " ") -match '## sky frames: round a new sky median ([\d.]+) ms, p90 ([\d.]+), worst [\d.]+ \| other frames median ([\d.]+) ms, p90 ([\d.]+)') {
        $swapP90 = [double]$Matches[2]; $otherP90 = [double]$Matches[4]
        "##        frames round a new sky: median {0} ms, p90 {1}; the others: median {2}, p90 {3}" -f $Matches[1], $swapP90, $Matches[3], $otherP90
        Check "p90 of the frames round a new sky over the others' (ms)" ($swapP90 - $otherP90) "<=" 2.0
    } else {
        Check "the frame times round each new sky were printed" 0 ">=" 1
    }
}
if (Wanted "water_glint") {
    "## --- the sun's glint on the test level's pool: no black hole in it"
    # The colour grading's shadows/highlights weights grew with the square of an HDR luminance:
    # the glint (hundreds) came out negative, black after its clamp.
    $skies = [ordered]@{ "photo" = @{}; "physical" = @{ LOCO_PHYSICAL_SKY = "1" }
        "sunset" = @{ LOCO_PHYSICAL_SKY = "1"; LOCO_DAY_CYCLE = "1"; LOCO_HOUR = "17.6"; LOCO_DAY_MINUTES = "100000" } }
    foreach ($name in $skies.Keys) {
        $dir = Join-Path $Out "water_glint_$name"
        New-Item -ItemType Directory -Force $dir | Out-Null
        Get-ChildItem $dir -Filter *.png | Remove-Item -Force
        $set = @{ LOCO_LEVEL = "scene:maps/test/scene.json"; LOCO_UI = "0"; LOCO_HUD = "0"; LOCO_NIGHT_VISION = "0"; LOCO_DUST = "0"
            LOCO_CAMERA = "look:-15.6,5.63,12,-17.2,0.73,3.4"; LOCO_CAPTURE = "$dir\"; LOCO_CAPTURE_TIMES = "4.5"; LOCO_CAPTURE_SCALE = "1"; LOCO_QUIT_AT = "5" }
        foreach ($k in $skies[$name].Keys) { $set[$k] = $skies[$name][$k] }
        foreach ($k in $set.Keys) { Set-Item "env:$k" $set[$k] }
        Push-Location "$BuildDir\run"
        try { $null = & "$BuildDir\RelWithDebInfo\loco_lab.exe" 2>&1 } finally { Pop-Location }
        foreach ($k in $set.Keys) { Remove-Item "env:$k" -ErrorAction SilentlyContinue }
        $shot = Get-ChildItem $dir -Filter *.png | Select-Object -First 1
        $black = -1
        if ($shot) {
            $p = Pixels $shot.FullName
            $black = 0
            for ($y = [int]($p.H * 0.3); $y -lt [int]($p.H * 0.8); ++$y) {
                for ($x = [int]($p.W * 0.3); $x -lt [int]($p.W * 0.7); ++$x) {
                    $i = $y * $p.Stride + $x * 4
                    if ([Math]::Max($p.Px[$i], [Math]::Max($p.Px[$i + 1], $p.Px[$i + 2])) -lt 3) { ++$black }
                }
            }
        }
        Check "$name sky: black pixels round the glint (no picture: -1)" $black "<=" 0
        if ($black -lt 0) { Check "$name sky: a picture was taken" 0 ">=" 1 }
    }
    # The sea at 17:12 looking at the low sun (the water lab): the glint a path of separate points
    # (owGlitter), as in _assets/reference/water/sun_glint_*; before, a smooth smear with none.
    $dir = Join-Path $Out "water_glitter"
    New-Item -ItemType Directory -Force $dir | Out-Null
    Get-ChildItem $dir -Filter *.png | Remove-Item -Force
    $set = @{ LOCO_LEVEL = "water"; LOCO_UI = "0"; LOCO_HUD = "0"; LOCO_NIGHT_VISION = "0"; LOCO_DUST = "0"; LOCO_CAMERA = "look:-10,3,10,24.3,0,29.7"
        LOCO_CAPTURE = "$dir\"; LOCO_CAPTURE_TIMES = "5"; LOCO_CAPTURE_SCALE = "1"; LOCO_QUIT_AT = "5.5"
        LOCO_PHYSICAL_SKY = "1"; LOCO_DAY_CYCLE = "1"; LOCO_HOUR = "17.2"; LOCO_DAY_MINUTES = "100000" }
    foreach ($k in $set.Keys) { Set-Item "env:$k" $set[$k] }
    Push-Location "$BuildDir\run"
    try { $null = & "$BuildDir\RelWithDebInfo\loco_lab.exe" 2>&1 } finally { Pop-Location }
    foreach ($k in $set.Keys) { Remove-Item "env:$k" -ErrorAction SilentlyContinue }
    $shot = Get-ChildItem $dir -Filter *.png | Select-Object -First 1
    $inPath = -1; $aside = -1
    if ($shot) {
        $p = Pixels $shot.FullName
        # Points: a pixel brighter than 235 and than its 8 neighbours by 25 (a lone point, not a smear).
        $offsets = @((-2 * $p.Stride - 8), (-2 * $p.Stride + 8), (2 * $p.Stride - 8), (2 * $p.Stride + 8))
        $count = {
            param($x0, $x1, $y0, $y1)
            $n = 0
            for ($y = [int]($p.H * $y0); $y -lt [int]($p.H * $y1); ++$y) {
                for ($x = [int]($p.W * $x0); $x -lt [int]($p.W * $x1); ++$x) {
                    $i = $y * $p.Stride + $x * 4
                    $l = [Math]::Max($p.Px[$i], [Math]::Max($p.Px[$i + 1], $p.Px[$i + 2]))
                    if ($l -lt 235) { continue }
                    $lone = $true
                    foreach ($d in $offsets) {
                        $j = $i + $d
                        if ([Math]::Max($p.Px[$j], [Math]::Max($p.Px[$j + 1], $p.Px[$j + 2])) -gt $l - 25) { $lone = $false; break }
                    }
                    if ($lone) { ++$n }
                }
            }
            $n
        }
        $inPath = & $count 0.40 0.62 0.55 0.98
        $aside  = & $count 0.03 0.25 0.55 0.98
    }
    "##        glitter points: {0} on the sun's path, {1} to the side" -f $inPath, $aside
    Check "points of light on the sun's path (a smooth glint: 18)" $inPath ">=" 100
    Check "points of light well to the side of it" $aside "<=" 3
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
if (Wanted "world_gi") {
    "## --- the world volume: the sky a place sees and the light its surfaces send, probes 2.5 m apart"
    # Under the city's awnings and in its recesses the sky was all there, as in the open. And a
    # build whose shaders were older than its exe read the probes from the wrong textures: the
    # whole gym blue. Each picture with the volume against the same without.
    $on = Shot "city_awnings"; $off = Shot "city_awnings" @{ LOCO_WORLD_GI = "0" }
    NoErrors $on "world volume"
    $d = Changed $on $off $whole 6
    Check "city, under the awnings: darker somewhere (the sky they hide)" ($d[0] * $pct) ">=" 5.0 "%"
    $m1 = Mean $on $whole; $m0 = Mean $off $whole
    Check "... the colour kept: blue over red, with over without" (($m1[2] / [Math]::Max($m1[0], 1)) / [Math]::Max($m0[2] / [Math]::Max($m0[0], 1), 1e-6)) "<=" 1.1
    $gon = Shot "gym_spawn"; $goff = Shot "gym_spawn" @{ LOCO_WORLD_GI = "0" }
    $g1 = Mean $gon $whole; $g0 = Mean $goff $whole
    Check "test level, the gym: blue over red, with over without" (($g1[2] / [Math]::Max($g1[0], 1)) / [Math]::Max($g0[2] / [Math]::Max($g0[0], 1), 1e-6)) "<=" 1.1
    Check "... brightness, with over without" ($g1[3] / [Math]::Max($g0[3], 1)) ">=" 0.8
    $ron = Shot "bake_noise"; $roff = Shot "bake_noise" @{ LOCO_WORLD_GI = "0" }
    $r = Changed $ron $roff $whole 4
    Check "a room with probes of its own: unchanged" (($r[0] + $r[1]) * $pct) "<=" 0.3 "%"
    Cost "the world volume (the city)" $on $off
}
# The torch's light traced on the processor (loco_tests reference: the beam and every bounce, by
# paths), for the torch held at `torch` in the torch's lab; the readings matching `only`.
$refExe = Join-Path $BuildDir "RelWithDebInfo\loco_tests.exe"
function RefRun([string]$torch, [string]$player = "", [string]$view = "", [string]$png = "", [string]$only = "^shadow_") {
    $a = @("reference", $torch, "-only", $only)
    if ($player) { $a += @("-player", $player) }
    if ($png) { $a += @("-image", $view, $png) }
    foreach ($v in $all) { Remove-Item "env:$v" -ErrorAction SilentlyContinue }
    Push-Location (Join-Path $BuildDir "run")
    try { $out = @(& $refExe @a 2>&1 | ForEach-Object { "$_" }) } finally { Pop-Location }
    $ref = @{}
    foreach ($l in $out) {
        if ($l -match '^## ref (\S+) direct (\S+) (\S+) (\S+) bounce1 (\S+) (\S+) (\S+) bounces (\S+) (\S+) (\S+) err (\S+) three (\S+) (\S+) (\S+)') {
            $direct = [double]$Matches[2] + [double]$Matches[3] + [double]$Matches[4]
            $light = ($direct + [double]$Matches[8] + [double]$Matches[9] + [double]$Matches[10]) / 3.0
            $three = ($direct + [double]$Matches[12] + [double]$Matches[13] + [double]$Matches[14]) / 3.0
            $ref[$Matches[1]] = [pscustomobject]@{ Light = $light; Three = $three; Err = [double]$Matches[11] }
        }
    }
    [pscustomobject]@{ Ref = $ref; Notes = @($out | Where-Object { $_ -match '^## (ref(:| time| image)|FAIL)' }) }
}
# The light falling at a reading as the picture shows it (radiance x pi / albedo: the floor
# 0.85, the walls 0.7); none where it is out of the picture or hidden.
function SeenLight($shot, [string]$name) {
    if (-not $shot.Readings.ContainsKey($name) -or $shot.Readings[$name].Hidden) { return $null }
    $r = $shot.Readings[$name]; $rho = if ($name -match 'wall') { 0.7 } else { 0.85 }
    ($r.R + $r.G + $r.B) / 3.0 * [Math]::PI / $rho
}
function SumLight($shot, [string]$name) { if ($shot.Torch.ContainsKey($name)) { $t = $shot.Torch[$name]; ($t.R + $t.G + $t.B) / 3.0 } else { $null } }
function Ratio($x, $y) { if ($null -eq $x -or $null -eq $y -or $y -le 1e-12) { $null } else { $x / $y } }
function Cell($x, [string]$f = "N3") { if ($null -eq $x) { "       -" } else { "{0,8:$f}" -f $x } }
# The torch's sections below hold the old path against the game's own patch sums: its three
# bounces sent as patches (LOCO_TORCH_FEEDBACK=0). As played (the probes' feedback): torch_ref.
if (Wanted "torch") {
    $script:pinned = @{ LOCO_TORCH_FEEDBACK = "0" }
    "## --- the torch (L): its beam, and the light the beam sends on (the torch's lab: the tunnel)"
    # In the torch's own lab (LOCO_LEVEL=gi: no sky, no sun, no lamp, nothing baked), the torch
    # held still in the tunnel and seen from behind it: the torch against none, and its beam alone
    # (LOCO_TORCH_BOUNCE=0) against the beam with what it sends on.
    $fix  = "59.7,1.4,2,-0.139,0,0.990"
    $on   = Shot "gi_tunnel_back" @{ LOCO_TORCH_FIX = $fix; LOCO_BOUNCE = "0" }
    $beam = Shot "gi_tunnel_back" @{ LOCO_TORCH_FIX = $fix; LOCO_BOUNCE = "0"; LOCO_TORCH_BOUNCE = "0" }
    $off  = Shot "gi_tunnel_back" @{ LOCO_BOUNCE = "0" }
    NoErrors $on "torch"
    $d = Changed $beam $off $whole 6
    Check "the beam: brighter where it falls" ($d[1] * $pct) ">=" 1.0 "%"
    Check "... and nothing darker" ($d[0] * $pct) "<=" 0.1 "%"
    $b = Changed $on $beam $whole 2
    Check "sent on: brighter round the beam (the tunnel's other walls, floor, ceiling)" ($b[1] * $pct) ">=" 0.5 "%"
    Check "... and nothing darker (no light taken)" ($b[0] * $pct) "<=" 0.1 "%"
    # The beam's own spot gains little from what it sends on: a reading on the left wall where the
    # beam falls, with over the beam alone (linear, before the picture is exposed and clipped).
    $spot = $on.Readings["tunnel_left_b"]; $spot0 = $beam.Readings["tunnel_left_b"]
    Check "... the spot itself, with over without" (($spot.R + $spot.G + $spot.B) / [Math]::Max($spot0.R + $spot0.G + $spot0.B, 1e-9)) "<=" 1.15
    "##        cost: the torch, beam and what it sends on (GPU)                  {0,9:N2} ms ({1:N2} with, {2:N2} without)" -f ($on.GpuMs - $off.GpuMs), $on.GpuMs, $off.GpuMs
    "##        cost: ... what it sends on alone (GPU; the probes' passes {0:N2} ms) {1,9:N2} ms" -f $on.GiMs, ($on.GpuMs - $beam.GpuMs)
}
if (Wanted "torch_gi") {
    $script:pinned = @{ LOCO_TORCH_FEEDBACK = "0" }
    "## --- the torch's bounced light, in the torch's lab (LOCO_LEVEL=gi: the torch the only light)"
    # The torch held at one point of the world (LOCO_TORCH_FIX), the camera free of it. What moves
    # is not bounced here (LOCO_BOUNCE=0: that pass reads the last frame's picture). Each reading's
    # bounce (the beam's own light there taken out: the same view with the beam alone) against the
    # patches summed there by the game itself, a ray to each ("## torch": light falling; times the
    # surface's colour over pi, what leaves it).
    $lum = { param($r) ($r.R + $r.G + $r.B) / 3.0 }
    function GiHeld($on, $beam, [hashtable]$albedo, $plain, [string]$prefix, [string]$skip = "") {
        $rows = @()
        foreach ($name in ($on.Readings.Keys | Sort-Object)) {
            if ($name -notmatch $prefix -or ($skip -and $name -match $skip) -or -not $on.Torch.ContainsKey($name) -or $on.Readings[$name].Hidden) { continue }
            $c = if ($albedo.ContainsKey($name)) { $albedo[$name] } else { $plain }
            $t = $on.Torch[$name]; $r = $on.Readings[$name]
            $want = ($t.R * $c[0] + $t.G * $c[1] + $t.B * $c[2]) / 3.0 / [Math]::PI
            $direct = 0.0
            if ($beam -and $beam.Readings.ContainsKey($name)) { $q = $beam.Readings[$name]; $direct = ($q.R + $q.G + $q.B) / 3.0 }
            $got = ($r.R + $r.G + $r.B) / 3.0 - $direct
            if ($want -le 1e-7) { continue }
            $rows += [pscustomobject]@{ Name = $name; Got = $got; Want = $want; Ratio = $got / $want; Direct = $direct; BlueRed = $r.B / [Math]::Max($r.R, 1e-9) }
        }
        $rows
    }
    function GiRows($rows) { $rows | ForEach-Object { "##        {0,-22} probes {1:N5}  patches summed {2:N5}  ratio {3:N2}  (the beam's own there {4:N5})" -f $_.Name, $_.Got, $_.Want, $_.Ratio, $_.Direct } }
    function GiWorst($rows) { $w = 0.0; foreach ($x in $rows) { $w = [Math]::Max($w, [Math]::Abs($x.Ratio - 1.0)) }; $w }
    function GiAll($rows) { $g = 0.0; $h = 0.0; foreach ($x in $rows) { $g += $x.Got; $h += $x.Want }; $g / [Math]::Max($h, 1e-9) }
    # The most a reading seen in two pictures differs between them (only those in both, lit).
    function GiAgree($s1, $s2, [string]$prefix, $beam1 = $null, $beam2 = $null) {
        $most = 0.0; $both = 0
        foreach ($name in $s1.Readings.Keys) {
            if ($name -notmatch $prefix -or -not $s2.Readings.ContainsKey($name) -or $s1.Readings[$name].Hidden -or $s2.Readings[$name].Hidden) { continue }
            $x = ($s1.Readings[$name].R + $s1.Readings[$name].G + $s1.Readings[$name].B) / 3.0
            $y = ($s2.Readings[$name].R + $s2.Readings[$name].G + $s2.Readings[$name].B) / 3.0
            if ($beam1 -and $beam1.Readings.ContainsKey($name)) { $x -= ($beam1.Readings[$name].R + $beam1.Readings[$name].G + $beam1.Readings[$name].B) / 3.0 }
            if ($beam2 -and $beam2.Readings.ContainsKey($name)) { $y -= ($beam2.Readings[$name].R + $beam2.Readings[$name].G + $beam2.Readings[$name].B) / 3.0 }
            if ($x -le 1e-7) { continue }
            $most = [Math]::Max($most, [Math]::Abs($y / $x - 1.0)); ++$both
        }
        @($most, $both)
    }
    function GiCost([string]$what, $on, $beam) {
        "##        cost: {0,-58} {1,9:N2} ms GPU (the probes' passes {2:N2} ms; {3:N2} with, {4:N2} the beam alone)" -f $what, ($on.GpuMs - $beam.GpuMs), $on.GiMs, $on.GpuMs, $beam.GpuMs
    }

    # --- gi_color: the closed room, far wall blue, right wall red and thin, a dark chamber behind it.
    "## --- gi_color"
    $at   = "0,1.4,-1.2,0,0,1"   # 1.2 m from the near wall, at the blue one
    $with = @{ LOCO_TORCH_FIX = $at; LOCO_BOUNCE = "0" }
    $a = Shot "gi_room_a" $with; $b = Shot "gi_room_b" $with
    $beam = Shot "gi_room_a" @{ LOCO_TORCH_FIX = $at; LOCO_BOUNCE = "0"; LOCO_TORCH_BOUNCE = "0" }
    NoErrors $a "torch_gi"
    # The floor behind the crate is left out here: the crate is 0.5 m, as far as the fine probes
    # are apart, and its shade lies inside one cell of them, the probe beside it seeing the lit wall
    # past it (the probes 2.2 times the patches summed there, measured). How much shade the probes
    # do keep is checked on its own below.
    $red3 = @{ gi_right = @(0.80, 0.08, 0.06) }
    $rows = @(GiHeld $a $beam $red3 @(0.7, 0.7, 0.7) '^gi_' 'leak|crate_shade') + @(GiHeld $b $null $red3 @(0.7, 0.7, 0.7) '^gi_' 'leak|crate_shade')
    GiRows $rows
    # (Measured 2026-12-08: every reading 0.99 to 1.08, all together 1.06; the probes' light a few
    # percent over the sum: the paint's highlight, which the sum leaves out.)
    Check "readings held against the patches summed" $rows.Count ">=" 8
    Check "the probes' light off the patches summed there, the worst reading" (GiWorst $rows) "<=" 0.15
    Check "... all the readings together (ratio)" (GiAll $rows) ">=" 0.92
    Check "... (and no brighter)" (GiAll $rows) "<=" 1.12
    # Only bounced light is read: with the beam alone the same points are black.
    Check "the beam alone at a floor reading, of the bounce there" ((& $lum $beam.Readings["gi_floor_b"]) / [Math]::Max((& $lum $a.Readings["gi_floor_b"]), 1e-9)) "<=" 0.01
    # White light off a blue wall is blue.
    $fa = $a.Readings["gi_floor_a"]
    Check "the pale floor by the blue wall: blue over red" ($fa.B / [Math]::Max($fa.R, 1e-9)) ">=" 2.0
    # It falls away evenly along the floor, with no step.
    $f = @("gi_floor_a", "gi_floor_b", "gi_floor_c", "gi_floor_d") | ForEach-Object { & $lum $a.Readings[$_] }
    Check "along the floor from the lit wall: each reading over the one before, the largest" ([Math]::Max($f[1] / $f[0], [Math]::Max($f[2] / $f[1], $f[3] / $f[2]))) "<=" 0.98
    Check "... the smallest (no step)" ([Math]::Min($f[1] / $f[0], [Math]::Min($f[2] / $f[1], $f[3] / $f[2]))) ">=" 0.45
    # The crate stands between its far side's floor and the lit wall. The patches summed say 0.31;
    # the probes, 0.5 m apart round a 0.5 m crate, keep part of it (0.63 measured).
    Check "behind the crate, of the same place across the room" ((& $lum $b.Readings["gi_crate_shade"]) / [Math]::Max((& $lum $b.Readings["gi_crate_open"]), 1e-9)) "<=" 0.75
    # The same light from another eye: the probes belong to the world, not to the picture. The
    # floor's readings, seen from both eyes within 50 degrees of straight on: a wall seen edge on
    # from one eye (gi_left, gi_near from gi_room_b, 87 degrees off) read 2 to 4% apart: the
    # paint's sheen, which goes with the eye (the floors: 0.1% apart, measured).
    $e = GiAgree $a $b '^gi_(floor_|crate_open)'
    Check "readings seen from both eyes" $e[1] ">=" 3
    Check "... the most one differs between the eyes" ($e[0] * $pct) "<=" 1.0 "%"
    # The matt floor is even: no specks, no dots (steps of 0..255 between neighbouring pixels).
    Check "the pale floor: detail (plain paint has none)" (Sharp $b @(0.35, 0.55, 0.75, 0.9)) "<=" 1.5
    # Behind the thin red wall: nothing.
    $leak = Shot "gi_leak" $with
    $room = & $lum $a.Readings["gi_floor_b"]
    foreach ($name in @("gi_leak_floor", "gi_leak_foot", "gi_leak_wall", "gi_leak_far")) {
        if (-not $leak.Readings.ContainsKey($name)) { Check "the chamber: $name in view" 0 ">=" 1; continue }
        Check "the chamber behind the thin wall, $name`: of the room's floor" ((& $lum $leak.Readings[$name]) / $room * $pct) "<=" 0.2 "%"
    }
    # The whole picture of the chamber against the same with no torch at all (the camera's
    # exposure in the lab lifts black to 13 of 255 with or without it).
    $dark = Shot "gi_leak" @{ LOCO_BOUNCE = "0" }
    $lk = Changed $leak $dark $whole 1
    Check "... the whole picture of it, with the torch over none: brighter by 2 of 255 or more" ($lk[1] * $pct) "<=" 0.01 "%"
    Check "... its mean, with over none (0..255)" ($lk[2] - $lk[3]) "<=" 0.1
    # At the pale wall the bounce keeps the torch's own colour; at the red one it is red.
    $pale = Shot "gi_room_b" @{ LOCO_TORCH_FIX = "0,1.4,0,-1,0,0"; LOCO_BOUNCE = "0" }
    $red  = Shot "gi_room_b" @{ LOCO_TORCH_FIX = "0,1.4,0,1,0,0"; LOCO_BOUNCE = "0" }
    $p = $pale.Readings["gi_floor_c"]; $q = $red.Readings["gi_floor_c"]
    Check "the torch at the pale wall, the floor: blue over red" ($p.B / [Math]::Max($p.R, 1e-9)) ">=" 0.6
    Check "... (no bluer than the torch's light and the far wall make it)" ($p.B / [Math]::Max($p.R, 1e-9)) "<=" 1.2
    Check "the torch at the red wall, the floor: red over blue" ($q.R / [Math]::Max($q.B, 1e-9)) ">=" 3.0
    # The camera swinging (LOCO_SPIN, from the player's own camera): two pictures 0.3 s apart in
    # the swing, the readings in both alike.
    $spin = Shot "gi_spin" @{ LOCO_TORCH_FIX = $at; LOCO_BOUNCE = "0"; LOCO_SPIN = "60" } "3.8" "0.3"
    $swing = 0.0; $seen = 0
    foreach ($name in $spin.Readings.Keys) {
        if ($name -notmatch '^gi_' -or -not $spin.NextReadings.ContainsKey($name) -or $spin.Readings[$name].Hidden -or $spin.NextReadings[$name].Hidden) { continue }
        $x = & $lum $spin.Readings[$name]; $y = & $lum $spin.NextReadings[$name]
        if ($x -le 1e-7) { continue }
        $swing = [Math]::Max($swing, [Math]::Abs($y / $x - 1.0)); ++$seen
    }
    Check "the camera swinging: readings in both pictures" $seen ">=" 2
    Check "... the most one differs between them" ($swing * $pct) "<=" 2.0 "%"
    GiCost "the torch's bounce, gi_color (177 patches)" $a $beam

    # --- gi_player: the player beside the torch in the colour room: what moves is lit too.
    "## --- gi_player"
    $pOn = Shot "gi_player" @{ LOCO_TORCH_FIX = $at; LOCO_BOUNCE = "0" }; $pOff = Shot "gi_player" @{ LOCO_TORCH_FIX = $at; LOCO_BOUNCE = "0"; LOCO_TORCH_BOUNCE = "0" }
    # The torso against the pale wall beside it in the same picture. (Measured in the test level at
    # its own exposure: the torso 0.68 of the wall; the clothes are darker than the paint, and the
    # body faces partly away from the blue wall.)
    $torso = @(0.44, 0.25, 0.56, 0.6); $beside = @(0.7, 0.2, 0.9, 0.6)
    $m1 = Mean $pOn $torso; $m0 = Mean $pOff $torso; $w1 = Mean $pOn $beside; $w0 = Mean $pOff $beside
    Check "the player beside the torch: what the bounce adds to the torso, of what it adds to the wall" (($m1[3] - $m0[3]) / [Math]::Max($w1[3] - $w0[3], 1e-6)) ">=" 0.4
    Check "... and lit blue by the wall (blue over red, with the bounce)" ($m1[2] / [Math]::Max($m1[0], 1e-9)) ">=" 1.15
    $d = Changed $pOn $pOff $whole 2
    Check "... nothing darker with it" ($d[0] * $pct) "<=" 0.1 "%"

    # --- gi_wall: one pale wall alone, cards facing it out of the beam: the first bounce alone.
    "## --- gi_wall"
    $wfix = "30,1.5,-3,0,0,1"
    $wa = Shot "gi_wall_a" @{ LOCO_TORCH_FIX = $wfix; LOCO_BOUNCE = "0" }; $wb = Shot "gi_wall_b" @{ LOCO_TORCH_FIX = $wfix; LOCO_BOUNCE = "0" }
    $wbeam = Shot "gi_wall_a" @{ LOCO_TORCH_FIX = $wfix; LOCO_BOUNCE = "0"; LOCO_TORCH_BOUNCE = "0" }
    $strip = @{ wall_floor_l = @(0.03, 0.03, 0.03); wall_floor_r = @(0.03, 0.03, 0.03) }
    $rows = @(GiHeld $wa $wbeam $strip @(0.7, 0.7, 0.7) '^wall_') + @(GiHeld $wb $null $strip @(0.7, 0.7, 0.7) '^wall_')
    GiRows $rows
    # The cards see the wall's spot 40 to 50 degrees off their face: the probes' four numbers a
    # colour (local_gi.glsl, giFacing) give 0.92 of the light falling there from that spot alone
    # (worked out from the wall summed finely, 2026-12-08), the probes between them a little less.
    Check "readings held against the patches summed" $rows.Count ">=" 4
    Check "the probes' light off the patches summed there, the worst reading" (GiWorst $rows) "<=" 0.15
    Check "... all the readings together (ratio)" (GiAll $rows) ">=" 0.85
    Check "... (and no brighter)" (GiAll $rows) "<=" 1.1
    # Against the lit wall itself summed finely (2 cm squares, each sending what the beam gives it,
    # as loco_tests torch_bounce does on the processor): what the patches stand for, worked out
    # without them. The cards' own light as read, over the fine sum times their colour over pi.
    $cards = @{ wall_card_l = @(28.4, 1.5, -1.5, 0, 0, 1); wall_card_r = @(31.6, 1.5, -1.5, 0, 0, 1); wall_card_low = @(28.8, 0.6, -1.0, 0, 0, 1); wall_card_high = @(31.0, 2.6, -1.2, 0, 0, 1) }
    $fine = 0.0; $nf = 0
    foreach ($shot in @($wa, $wb)) {
        foreach ($name in $cards.Keys) {
            if (-not $shot.Readings.ContainsKey($name) -or $shot.Readings[$name].Hidden) { continue }
            $c = $cards[$name]
            $want = 0.7 * [GiWall]::Fine($c[0], $c[1] + 0.08 * $c[4], $c[2] + 0.08 * $c[5], $c[3], $c[4], $c[5]) / [Math]::PI
            $got  = & $lum $shot.Readings[$name]
            "##        {0,-22} probes {1:N5}  the wall summed finely {2:N5}  ratio {3:N2}" -f $name, $got, $want, ($got / $want)
            $fine = [Math]::Max($fine, [Math]::Abs($got / $want - 1.0)); ++$nf
        }
    }
    Check "cards held against the lit wall summed finely" $nf ">=" 2
    Check "... the worst card off it (0.08 of it the four numbers' own, above)" $fine "<=" 0.2
    $e = GiAgree $wa $wb '^wall_'
    "##        readings seen from both eyes: {0}" -f $e[1]
    if ($e[1] -ge 1) { Check "... the most one differs between the eyes" ($e[0] * $pct) "<=" 1.0 "%" }
    GiCost "the torch's bounce, gi_wall" $wa $wbeam

    # --- gi_tunnel: a closed grey corridor and a branch round a corner, the torch along it turned
    # 8 degrees to its left wall (the pipe at night where the dots were reported).
    "## --- gi_tunnel"
    $tfix = "59.7,1.4,2,-0.139,0,0.990"
    $tw = @{ LOCO_TORCH_FIX = $tfix; LOCO_BOUNCE = "0" }
    $tb = Shot "gi_tunnel_back" $tw; $tbBeam = Shot "gi_tunnel_back" @{ LOCO_TORCH_FIX = $tfix; LOCO_BOUNCE = "0"; LOCO_TORCH_BOUNCE = "0" }
    $te = Shot "gi_tunnel_end" $tw; $teBeam = Shot "gi_tunnel_end" @{ LOCO_TORCH_FIX = $tfix; LOCO_BOUNCE = "0"; LOCO_TORCH_BOUNCE = "0" }
    $tr = Shot "gi_tunnel_branch" $tw
    NoErrors $tb "gi_tunnel"
    # Readings in the beam carry far more of its own light than of the bounce: taken out, what is
    # left is a small difference of two large numbers. Held only where the bounce is at least a
    # fifth of what is read.
    $rows = @(GiHeld $tb $tbBeam @{} @(0.5, 0.5, 0.5) '^tunnel_') + @(GiHeld $te $teBeam @{} @(0.5, 0.5, 0.5) '^tunnel_') + @(GiHeld $tr $null @{} @(0.5, 0.5, 0.5) '^tunnel_')
    $rows = @($rows | Where-Object { $_.Got -ge 0.25 * $_.Direct })
    GiRows $rows
    # (The leg's end wall, 12 m along, lies past the fine probes' box, which reaches 5.75 m round
    # a point 3 m short of where the light lands: there only the coarse probes, 2 m apart over a
    # leg 2 m wide, hold the light. Shown above, held below only for being lit and dimmer.)
    $legEnd = @($rows | Where-Object { $_.Name -eq 'tunnel_leg_end' })
    $rows = @($rows | Where-Object { $_.Name -ne 'tunnel_leg_end' })
    Check "readings held against the patches summed" $rows.Count ">=" 10
    Check "the probes' light off the patches summed there, the worst reading" (GiWorst $rows) "<=" 0.2
    Check "... all the readings together (ratio)" (GiAll $rows) ">=" 0.9
    Check "... (and no brighter)" (GiAll $rows) "<=" 1.1
    # Round the corner: lit (by the second and third bounce), and less than before it.
    $legs = @($rows | Where-Object { $_.Name -match 'leg_' }) + $legEnd; $side = @($rows | Where-Object { $_.Name -eq 'tunnel_branch_side' })
    Check "round the branch's corner: readings" $legs.Count ">=" 1
    if ($legs.Count -ge 1) {
        $lo = ($legs | Measure-Object -Property Got -Minimum).Minimum; $hi = ($legs | Measure-Object -Property Got -Maximum).Maximum
        Check "... lit (the smallest, linear)" $lo ">=" 1e-5
        if ($side.Count -ge 1) { Check "... dimmer than before the corner (the brightest, of the branch's outer wall)" ($hi / [Math]::Max($side[0].Got, 1e-9)) "<=" 0.5 }
    }
    # Along the floor and the ceiling past the torch's spot, falling: no step between readings.
    # From both ends every wall, floor and ceiling is seen nearly edge on, where the paint's sheen
    # goes with the eye: the beam alone, which no probe carries, differs as much between the ends.
    # So the ends are held against the beam's own difference, not against nothing.
    $e = GiAgree $tb $te '^tunnel_' $tbBeam $teBeam
    $e0 = GiAgree $tbBeam $teBeam '^tunnel_'
    "##        the beam alone, the most a reading differs between the ends: {0:N1} % ({1} readings)" -f ($e0[0] * $pct), $e0[1]
    Check "readings seen from both ends" $e[1] ">=" 4
    Check "... the most one's bounce differs between the ends, over the beam's own" ($e[0] / [Math]::Max($e0[0], 1e-6)) "<=" 1.5
    # Held still, seen still: two pictures 0.3 s apart the same (no flicker).
    $still = Shot "gi_tunnel_back" $tw "4" "0.3"
    Check "held still, seen still: mean change between two pictures 0.3 s apart (0..255)" (Flicker $still $whole) "<=" 0.2
    # The player's own camera swinging (LOCO_SPIN) inside the tunnel: the readings alike.
    $spin = Shot "gi_tunnel_spin" @{ LOCO_TORCH_FIX = $tfix; LOCO_BOUNCE = "0"; LOCO_SPIN = "60" } "3.8" "0.3"
    $swing = 0.0; $seen = 0
    foreach ($name in $spin.Readings.Keys) {
        if ($name -notmatch '^tunnel_' -or -not $spin.NextReadings.ContainsKey($name) -or $spin.Readings[$name].Hidden -or $spin.NextReadings[$name].Hidden) { continue }
        $x = & $lum $spin.Readings[$name]; $y = & $lum $spin.NextReadings[$name]
        if ($x -le 1e-7) { continue }
        $swing = [Math]::Max($swing, [Math]::Abs($y / $x - 1.0)); ++$seen
    }
    $spin0 = Shot "gi_tunnel_spin" @{ LOCO_TORCH_FIX = $tfix; LOCO_BOUNCE = "0"; LOCO_SPIN = "60"; LOCO_TORCH_BOUNCE = "0" } "3.8" "0.3"
    $swing0 = 0.0
    foreach ($name in $spin0.Readings.Keys) {
        if ($name -notmatch '^tunnel_' -or -not $spin0.NextReadings.ContainsKey($name) -or $spin0.Readings[$name].Hidden -or $spin0.NextReadings[$name].Hidden) { continue }
        $x = & $lum $spin0.Readings[$name]; $y = & $lum $spin0.NextReadings[$name]
        if ($x -le 1e-7) { continue }
        $swing0 = [Math]::Max($swing0, [Math]::Abs($y / $x - 1.0))
    }
    "##        the beam alone, the camera swinging: the most a reading differs {0:N1} %" -f ($swing0 * $pct)
    Check "the camera swinging: readings in both pictures" $seen ">=" 2
    Check "... the most one differs between them, over the beam alone's" ($swing / [Math]::Max($swing0, 1e-6)) "<=" 1.5
    # The torch turning (LOCO_TORCH_SWING: 30 degrees a second about the vertical, from 2 s to 3 s
    # of the game's time, then held): mid-swing, one frame to the next, the picture moves by no
    # more with the bounce than the beam alone moves it (what the bounce adds moves with it, it
    # does not jump).
    $turn = "30,2.0,3.0"
    # (Pictures 50 ms apart, a dozen frames: one frame apart, whether the second picture came one
    # frame or two after the first doubled the step from one run to the next.)
    $mid  = Shot "gi_tunnel_back" @{ LOCO_TORCH_FIX = $tfix; LOCO_BOUNCE = "0"; LOCO_TORCH_SWING = $turn } "3.0" "0.05"
    $mid0 = Shot "gi_tunnel_back" @{ LOCO_TORCH_FIX = $tfix; LOCO_BOUNCE = "0"; LOCO_TORCH_SWING = $turn; LOCO_TORCH_BOUNCE = "0" } "3.0" "0.05"
    # (Each as a share of its picture's brightness: the bounce lights the whole tunnel, and a
    # brighter picture moves by more for the same turn.)
    $st = Flicker $mid $whole; $st0 = Flicker $mid0 $whole
    $mb = (Mean $mid $whole)[3]; $mb0 = (Mean $mid0 $whole)[3]
    "##        mid-swing, one frame to the next: {0:N3} of {1:N1} with the bounce, {2:N3} of {3:N1} the beam alone (0..255)" -f $st, $mb, $st0, $mb0
    Check "the torch turning: the step a frame of the picture's brightness, with the bounce over the beam alone" (($st / [Math]::Max($mb, 1e-6)) / [Math]::Max($st0 / [Math]::Max($mb0, 1e-6), 1e-9)) "<=" 1.3
    Check "... the beam's step seen (the check sees the turn)" $st0 ">=" 0.3
    # 1 s after it stopped, the light the same as with the torch held at that last way from the
    # start: nothing of where it pointed before is left.
    $after = Shot "gi_tunnel_back" @{ LOCO_TORCH_FIX = $tfix; LOCO_BOUNCE = "0"; LOCO_TORCH_SWING = $turn } "4.5"
    # (Turned the same 30 degrees before the first frame, by the same sum: a way written out to
    # three places is 0.02 degrees off, and moves a third bounce's ray enough to change a reading
    # by 1%.)
    $there = Shot "gi_tunnel_back" @{ LOCO_TORCH_FIX = $tfix; LOCO_BOUNCE = "0"; LOCO_TORCH_SWING = "30,-1,0" } "4.5"
    $e = GiAgree $after $there '^tunnel_'
    Check "after the turn: readings" $e[1] ">=" 4
    # (Measured 0.93 and 1.01%, on the readings by the torch only; with the beam alone the two
    # read the same to the last digit. Where the 1% comes from is not found: the probes blend
    # over 60 ms and the pictures are 1 s after the turn. Light left where the beam was would be
    # tens of percent.)
    Check "... the most one differs from the torch held there from the start" ($e[0] * $pct) "<=" 2.0 "%"
    GiCost "the torch's bounce, gi_tunnel" $tb $tbBeam

    # --- gi_cubes: the game as played, with the screen's own bounce on (every check above turns it
    # off: it reads the last frame's picture). That pass took the beam's disc on the wall again, a
    # few rays to the pixel: the torch's bounce counted twice within 2 m of the disc, and grain on
    # the floor and the ceiling by the beam's edge. It now leaves out what stands still in the
    # torch's cone (SetLocalGiLight), so with it on the picture is that without it, but for what
    # the player's own body sends on.
    "## --- gi_cubes"
    $cfix = "120,1.4,0.6,0.1,-0.12,1"
    $cOn = Shot "gi_cubes_a" @{ LOCO_TORCH_FIX = $cfix }; $cOff = Shot "gi_cubes_a" @{ LOCO_TORCH_FIX = $cfix; LOCO_BOUNCE = "0" }
    NoErrors $cOn "gi_cubes"
    $byBeam = @(0.57, 0.65, 0.70, 0.84)  # the white floor under the disc, clear of the cubes
    $c1 = Mean $cOn $whole; $c0 = Mean $cOff $whole; $f1 = Mean $cOn $byBeam; $f0 = Mean $cOff $byBeam
    "##        the picture {0:N1} with the screen's bounce, {1:N1} without; the floor by the beam {2:N1} and {3:N1} (0..255)" -f $c1[3], $c0[3], $f1[3], $f0[3]
    # (Measured 1.037: what is left is the light off the player's body and off walls the probes lit.)
    Check "the screen's bounce on: the picture's brightness over that without it" ($c1[3] / [Math]::Max($c0[3], 1e-6)) "<=" 1.05
    Check "... the floor by the beam's edge, the same" ($f1[3] / [Math]::Max($f0[3], 1e-6)) "<=" 1.04
    Check "... specks there (over half again the 5 x 5 round them, by 6 of 255)" ((Specks $cOn $byBeam) * $pct) "<=" 0.05 "%"

    # --- gi_textured: the colour room in rough concrete. The old bounce lamps left dots on such a
    # wall: each a highlight on a bump of its normal map, a few pixels far brighter than round them.
    "## --- gi_textured"
    $xfix = "90,1.4,-1.2,0,0,1"
    $x  = Shot "gi_tex_a" @{ LOCO_TORCH_FIX = $xfix; LOCO_BOUNCE = "0" }
    $x0 = Shot "gi_tex_a" @{ LOCO_TORCH_FIX = $xfix; LOCO_BOUNCE = "0"; LOCO_TORCH_BOUNCE = "0" }
    NoErrors $x "gi_textured"
    # The left wall and the floor, out of the beam: lit by the bounce alone.
    $wallRegion = @(0.62, 0.05, 0.95, 0.45); $floorRegion = @(0.2, 0.6, 0.7, 0.95)
    $regions = [ordered]@{ "the left wall" = $wallRegion; "the floor" = $floorRegion }
    foreach ($k in $regions.Keys) {
        $reg = $regions[$k]
        $m = Mean $x $reg; $m0 = Mean $x0 $reg
        "##        {0}: brightness {1:N1} with the bounce, {2:N1} the beam alone (0..255)" -f $k, $m[3], $m0[3]
        Check "rough concrete, $k out of the beam: lit by the bounce (0..255)" $m[3] ">=" 20
        Check "... specks (over half again the 5 x 5 round them, by 6 of 255)" ((Specks $x $reg) * $pct) "<=" 0.05 "%"
        Check "... a speck put in every 500th pixel: counted (the check sees specks)" ((Specks $x $reg 500) * $pct) ">=" 0.15 "%"
    }
    $rows = @(GiHeld $x $x0 @{ tex_right = @(0.80, 0.08, 0.06) } @(0.7, 0.7, 0.7) '^tex_' 'leak|crate_shade')
    GiRows $rows
    "##        (the concrete's own colour varies over its texture: these ratios are shown, not held)"
    GiCost "the torch's bounce, gi_textured" $x $x0
}
$script:pinned = @{}
if (Wanted "torch_ref") {
    "## --- the torch's bounced light against light traced on the processor (gi_shadow, x 150: loco_tests reference)"
    # The shadow room: closed, white floor, pale walls, the wall at x -3 red; the torch along -x at
    # it. Torch A with the pillar behind it (the player out on the pad), torch B with the player
    # behind it (at gi_shadow_in). Each reading's light as traced (the beam and every bounce:
    # loco_tests reference) against the game's: the picture's radiance there turned back into
    # light falling (times pi over the surface's colour), with the screen's own bounce off
    # (LOCO_BOUNCE=0) and on (as played); and the game's patches summed there ("## torch", 8 cm
    # off the surface, three bounces). Then for each spot behind the pillar or the body, its light
    # over that of the spot 1.2 m aside in the open: its shade. The shade is shown, not held.
    $cases = @(
        @{ Tag = "a"; What = "torch A, the pillar behind it (player on the pad)"; Torch = "150,1.4,-2,-1,0,0"; View = "gi_shadow_a"; Player = ""; Eye = "150.2,2.6,0.9,152.2,0.4,-1.4" },
        @{ Tag = "b"; What = "torch B, the player behind it (gi_shadow_in)"; Torch = "150,1.4,2,-1,0,0"; View = "gi_shadow_b"; Player = "gi_shadow_in"; Eye = "150.2,2.6,-0.9,152.2,0.4,1.4" })
    foreach ($c in $cases) {
        "## --- $($c.What)"
        $png = ""
        if ($Keep) { New-Item -ItemType Directory -Force $Out | Out-Null; $png = Join-Path $Out "ref_$($c.View).png" }
        $run = RefRun $c.Torch $c.Player $c.Eye $png
        $run.Notes | ForEach-Object { "##        " + $_.Substring(3) }
        $ref = $run.Ref
        Check "traced readings ($($c.Tag))" $ref.Count ">=" 10
        $off = Shot $c.View @{ LOCO_TORCH_FIX = $c.Torch; LOCO_BOUNCE = "0" }
        $on  = Shot $c.View @{ LOCO_TORCH_FIX = $c.Torch }
        NoErrors $off "torch_ref $($c.Tag), the screen's bounce off"
        NoErrors $on "torch_ref $($c.Tag), as played"
        $was = Shot $c.View @{ LOCO_TORCH_FIX = $c.Torch; LOCO_BOUNCE = "0"; LOCO_TORCH_FEEDBACK = "0" }
        "##        the probes' passes on the GPU: {0:N2} ms (59 patches and the feedback), {1:N2} ms the old path (177 patches, LOCO_TORCH_FEEDBACK=0)" -f $off.GiMs, $was.GiMs
        "##        {0,-24} {1,8} {2,6} {3,8} | {4,8} {5,8} | {6,8} {7,8} | {8,8} {9,8}" -f "reading", "traced", "err %", "3 of it", "bounce 0", "ratio", "played", "ratio", "patches", "ratio"
        $names = @($ref.Keys | Where-Object { $_ -match "^shadow_$($c.Tag)_" } | Sort-Object)
        $worst = @{ off = 0.0; on = 0.0 }; $held = @{ off = 0; on = 0 }
        foreach ($n in $names) {
            $t = $ref[$n].Light; $g0 = SeenLight $off $n; $g1 = SeenLight $on $n; $p = SumLight $off $n
            "##        {0,-24} {1} {2,6:N2} {3} | {4} {5} | {6} {7} | {8} {9}" -f $n, (Cell $t "N5"), (100.0 * $ref[$n].Err / [Math]::Max($t, 1e-12)), (Cell ($ref[$n].Three / [Math]::Max($t, 1e-12)) "N2"), (Cell $g0 "N5"), (Cell (Ratio $g0 $t) "N2"), (Cell $g1 "N5"), (Cell (Ratio $g1 $t) "N2"), (Cell $p "N5"), (Cell (Ratio $p $t) "N2")
            if ($n -match '_open') {
                if ($null -ne $g0) { $worst.off = [Math]::Max($worst.off, [Math]::Abs($g0 / $t - 1.0)); $held.off++ }
                if ($null -ne $g1) { $worst.on = [Math]::Max($worst.on, [Math]::Abs($g1 / $t - 1.0)); $held.on++ }
            }
        }
        # Behind over open, each distance: the shade, traced, in the picture, in the patches summed.
        "##        {0,-24} {1,8} | {2,8} | {3,8} | {4,8}   (behind over open)" -f "shade", "traced", "bounce 0", "played", "patches"
        foreach ($s in @("15", "40", "80", "140", "wall")) {
            $b = if ($s -eq "wall") { "shadow_$($c.Tag)_wall_behind" } else { "shadow_$($c.Tag)_behind_$s" }
            $o = if ($s -eq "wall") { "shadow_$($c.Tag)_wall_open" } else { "shadow_$($c.Tag)_open_$s" }
            if (-not $ref.ContainsKey($b) -or -not $ref.ContainsKey($o)) { continue }
            "##        {0,-24} {1} | {2} | {3} | {4}" -f "$($c.Tag) $s", (Cell (Ratio $ref[$b].Light $ref[$o].Light)), (Cell (Ratio (SeenLight $off $b) (SeenLight $off $o))), (Cell (Ratio (SeenLight $on $b) (SeenLight $on $o))), (Cell (Ratio (SumLight $off $b) (SumLight $off $o)))
        }
        Check "open readings in the picture ($($c.Tag), the screen's bounce off)" $held.off ">=" 4
        Check "... the worst off the traced light (share)" $worst.off "<=" 0.2
        Check "open readings in the picture ($($c.Tag), as played)" $held.on ">=" 4
        Check "... the worst off the traced light (share)" $worst.on "<=" 0.2
    }
    # The probes' feedback (as played) takes nothing through the 4 cm red wall of gi_color: the
    # chamber behind it as dark as with no torch.
    "## --- gi_color, the chamber behind the thin wall, as played (the probes' feedback on)"
    $lumOf = { param($r) ($r.R + $r.G + $r.B) / 3.0 }
    $with = @{ LOCO_TORCH_FIX = "0,1.4,-1.2,0,0,1"; LOCO_BOUNCE = "0" }
    $room = & $lumOf (Shot "gi_room_a" $with).Readings["gi_floor_b"]
    $leak = Shot "gi_leak" $with
    foreach ($name in @("gi_leak_floor", "gi_leak_foot", "gi_leak_wall", "gi_leak_far")) {
        if (-not $leak.Readings.ContainsKey($name)) { Check "the chamber: $name in view" 0 ">=" 1; continue }
        "##        {0,-22} {1:E3} (the room's floor {2:N5})" -f $name, (& $lumOf $leak.Readings[$name]), $room
        Check "the chamber behind the thin wall, $name`: of the room's floor" ((& $lumOf $leak.Readings[$name]) / $room * $pct) "<=" 0.0 "%"
    }
    $lk = Changed $leak (Shot "gi_leak" @{ LOCO_BOUNCE = "0" }) $whole 1
    Check "... the whole picture of it, with the torch over none: brighter by 2 of 255 or more" ($lk[1] * $pct) "<=" 0.01 "%"
    Check "... its mean, with over none (0..255)" ($lk[2] - $lk[3]) "<=" 0.1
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
if (Wanted "cluster_lod") {
    "## --- cluster geometry (LOCO_LEVEL=clusters: rocks and logs near and out to 400 m, se::ClusterRenderer)"
    # Its detail is chosen cluster by cluster on the GPU, each error under a pixel: what it leaves
    # out must not show. Against the same view drawn nearly whole (an error of a tenth of a pixel),
    # and drawn coarse (8 pixels) to show the comparison does see a difference.
    $seen = @{}
    foreach ($view in "clusters_near", "clusters_field") {
        $one    = Shot $view @{ LOCO_CLUSTER_PIXELS = "1" } "6"
        $fine   = Shot $view @{ LOCO_CLUSTER_PIXELS = "0.1" } "6"
        $coarse = Shot $view @{ LOCO_CLUSTER_PIXELS = "8" } "6"
        $seen[$view] = $one
        NoErrors $one $view
        $d = Changed $one $fine $whole 8; $c = Changed $coarse $fine $whole 8
        $dOne = ($d[0] + $d[1]) * $pct; $dCoarse = ($c[0] + $c[1]) * $pct
        Check "$view`: errors under 1 px against nearly whole, pixels changed by over 8 of 255" $dOne "<=" 0.5 "%"
        Check "... under 8 px against nearly whole (the comparison sees what LOD does)" $dCoarse ">=" ([Math]::Max(4.0 * $dOne, 0.05)) "%"
        if ($one.Clu) {
            Check "... the GPU chose the clusters the CPU works out (difference, of the CPU's)" ([Math]::Abs($one.Clu.Clusters - $one.Clu.CpuClusters) / [Math]::Max($one.Clu.CpuClusters, 1)) "<=" 0.001
            Check "... triangles drawn, share of every copy whole" ($one.Clu.Triangles / [Math]::Max($one.Clu.Full, 1) * $pct) "<=" 2.0 "%"
            Check "... no list ran out of room (overflow)" ([int]$one.Clu.Overflow) "<=" 0
            "##        {0,-66} {1:N2} M of {2:N0} M triangles, {3} clusters; shadows {4:N2} M; frame {5:N2} ms, GPU {6:N2} ms" -f "... $view drawn", ($one.Clu.Triangles * 1e-6), ($one.Clu.Full * 1e-6), $one.Clu.Clusters, ($one.Clu.ShadowTriangles * 1e-6), $one.Ms, $one.GpuMs
        } else { Check "... the game reports its cluster lists (## clusters line)" 0 ">=" 1 }
    }
    # Off the path. The LodModel (LOCO_CLUSTER_LOD=0) and the engine's cluster geometry off
    # (SE_CLUSTERS=0, the LodModel then too): the same field, the same plants.
    $lod = Shot "clusters_field" @{ LOCO_CLUSTER_LOD = "0" } "6"
    $off = Shot "clusters_field" @{ SE_CLUSTERS = "0" } "6"
    NoErrors $lod "clusters_field, the LodModel"
    Check "the LodModel: no cluster lists" ([int]($null -ne $lod.Clu)) "<=" 0
    $l = Changed $lod $seen["clusters_field"] $whole 8
    Check "... its field against the clusters' (the LodModel strays by up to 3 px), pixels changed" (($l[0] + $l[1]) * $pct) "<=" 3.0 "%"
    $o = Changed $off $lod $whole 2
    Check "the engine's clusters off: the LodModel's picture, pixels changed" (($o[0] + $o[1]) * $pct) "<=" 0.1 "%"
    Cost "cluster geometry against the LodModel (clusters_field)" $seen["clusters_field"] $lod
    # The eye inside a boulder: clusters behind the near plane and around the eye.
    $in = Shot "clusters_inside" @{} "6"
    NoErrors $in "clusters_inside"
    if ($in.Clu) { Check "clusters_inside: the GPU's choice is the CPU's (difference, of the CPU's)" ([Math]::Abs($in.Clu.Clusters - $in.Clu.CpuClusters) / [Math]::Max($in.Clu.CpuClusters, 1)) "<=" 0.001 }
    else { Check "clusters_inside: the game reports its cluster lists" 0 ">=" 1 }
    # A list too short (SE_CLUSTER_CAPACITY=2000): said, and what fits drawn, nothing broken.
    $short = Shot "clusters_field" @{ SE_CLUSTER_CAPACITY = "2000" } "6"
    NoErrors $short "clusters_field, lists of 2000"
    if ($short.Clu) {
        Check "lists of 2000: the overflow is reported" ([int]$short.Clu.Overflow) ">=" 1
        Check "... and no more than 2000 clusters drawn" $short.Clu.Clusters "<=" 2000
    } else { Check "lists of 2000: the game reports its cluster lists" 0 ">=" 1 }
}
if (Wanted "auto_clusters") {
    "## --- every static mesh as cluster geometry (the test level, se::AutoClusters)"
    # Made by itself as it is first drawn (its clusters built on workers, kept in the cache): the
    # picture must be the one the meshes drew before, the GPU's choice the CPU's, and the debug view
    # (F9, SE_CLUSTER_VIEW) must colour what is drawn, the apartment's lightmapped rooms too.
    foreach ($view in "gym_spawn", "apartment_living", "yard_containers") {
        $on  = Shot $view @{} "10"
        $off = Shot $view @{ SE_AUTO_CLUSTERS = "0" } "10"
        $viz = Shot $view @{ SE_CLUSTER_VIEW = "clusters" } "10"
        NoErrors $on $view
        if ($on.Auto) {
            Check "$view`: static meshes made cluster geometry" $on.Auto.Ready ">=" 1
            Check "... none still building at the picture" $on.Auto.Building "<=" 0
            Check "... copies placed as clusters in the last frame" $on.Auto.Placed ">=" 1
            "##        {0,-66} {1} made ({2:N0} triangles), {3} refused, {4} placed, {5} drawn as before" -f "... $view", $on.Auto.Ready, $on.Auto.Triangles, $on.Auto.Refused, $on.Auto.Placed, $on.Auto.Declined
        } else { Check "$view`: the game reports what was made (## auto clusters line)" 0 ">=" 1 }
        $d = Changed $on $off $whole 8
        Check "... against the meshes drawn as before (SE_AUTO_CLUSTERS=0), pixels changed by over 8 of 255" (($d[0] + $d[1]) * $pct) "<=" 0.5 "%"
        $v = Changed $viz $on $whole 8
        Check "... the debug view colours what is drawn, pixels changed" (($v[0] + $v[1]) * $pct) ">=" 20.0 "%"
        if ($on.Clu) {
            Check "... the GPU chose the clusters the CPU works out (difference, of the CPU's)" ([Math]::Abs($on.Clu.Clusters - $on.Clu.CpuClusters) / [Math]::Max($on.Clu.CpuClusters, 1)) "<=" 0.001
            Check "... no list ran out of room (overflow)" ([int]$on.Clu.Overflow) "<=" 0
            "##        {0,-66} {1:N0} of {2:N0} triangles, {3} clusters; shadows {4:N0}" -f "... $view drawn", $on.Clu.Triangles, $on.Clu.Full, $on.Clu.Clusters, $on.Clu.ShadowTriangles
        } else { Check "... the game reports its cluster lists (## clusters line)" 0 ">=" 1 }
        Cost "every static mesh as cluster geometry ($view)" $on $off
        "##        {0,-66} {1,9:N2} ms ({2:N2} with, {3:N2} without)" -f "... on the GPU (the frame's time above is the CPU's, it varies 3 ms)", ($on.GpuMs - $off.GpuMs), $on.GpuMs, $off.GpuMs
    }
    # Off the path: off, the debug view has nothing to colour; the engine's clusters off altogether,
    # the meshes drawn as before.
    $offViz = Shot "gym_spawn" @{ SE_AUTO_CLUSTERS = "0"; SE_CLUSTER_VIEW = "clusters" } "10"
    $off    = Shot "gym_spawn" @{ SE_AUTO_CLUSTERS = "0" } "10"
    $v = Changed $offViz $off $whole 8
    Check "off: the debug view colours nothing, pixels changed (two runs differ by 0.2: an NPC's idle)" (($v[0] + $v[1]) * $pct) "<=" 0.5 "%"
    $none = Shot "gym_spawn" @{ SE_CLUSTERS = "0" } "10"
    NoErrors $none "gym_spawn, the engine's clusters off"
    Check "the engine's clusters off: nothing made" ([int]($null -ne $none.Auto -and $none.Auto.Ready -gt 0)) "<=" 0
    $n = Changed $none $off $whole 8
    Check "... the meshes drawn as before, pixels changed (two runs differ by 0.2: an NPC's idle)" (($n[0] + $n[1]) * $pct) "<=" 0.5 "%"
}
if (Wanted "skinned_clusters") {
    "## --- skinned meshes as cluster geometry (the crowd's lab, se::AutoClusters::PlaceSkinned)"
    # Its 400 figures posed by their bones in the cluster fetch, from a bank of poses: the picture
    # must be the one the skinned shader drew (the same bank: only the drawing differs), the GPU's
    # choice the CPU's, its far figures drawn coarser (their bind pose in centimetres, z up, must
    # be read where the pose puts it), and the debug view must colour the figures.
    # (The figures held at one time, LOCO_CROWD_TIME: the moment a picture is taken at depends on
    # what a frame costs, and the bank's poses change 30 times a second.)
    foreach ($view in "crowd_close", "crowd_wide") {
        $on  = Shot $view @{ LOCO_CROWD_TIME = "3" } "10"
        $off = Shot $view @{ LOCO_CROWD_TIME = "3"; SE_SKINNED_CLUSTERS = "0" } "10"
        $viz = Shot $view @{ LOCO_CROWD_TIME = "3"; SE_CLUSTER_VIEW = "clusters" } "10"
        $vizOff = Shot $view @{ LOCO_CROWD_TIME = "3"; SE_CLUSTER_VIEW = "clusters"; SE_SKINNED_CLUSTERS = "0" } "10"
        NoErrors $on $view
        if ($on.Auto -and $on.Crowd) {
            Check "$view`: every figure placed as cluster geometry (copies, of the figures)" ($on.Auto.SkinnedPlaced / [Math]::Max($on.Crowd.Figures, 1)) ">=" 1.0
            Check "... posed from the bank: what posing costs the CPU a frame" $on.Crowd.PoseMs "<=" 0.5 "ms"
            "##        {0,-66} {1} figures, {2} skinned meshes made, {3} poses in the bank" -f "... $view", $on.Crowd.Figures, $on.Auto.SkinnedMade, $on.Crowd.Bank
        } else { Check "$view`: the game reports the crowd and what was made (## crowd, ## auto clusters)" 0 ">=" 1 }
        # The figures' outlines and shadows against the skinned shader's (the lab without them the
        # ground both are read off; the ambient occlusion off, which the skinned shader never had).
        # Inside the outline the shading differs: model.frag lights them as the world (its ambient,
        # the occlusion), skinned_model.frag with its own ambient: reported, not checked.
        $empty = Shot $view @{ LOCO_CROWD = "0"; LOCO_AO = "0" } "10"
        $onAo  = Shot $view @{ LOCO_CROWD_TIME = "3"; LOCO_AO = "0" } "10"
        $offAo = Shot $view @{ LOCO_CROWD_TIME = "3"; LOCO_AO = "0"; SE_SKINNED_CLUSTERS = "0" } "10"
        $o = Outline $empty $onAo $offAo 30
        Check "... outlines and shadows against the skinned shader's: pixels in one only, of either's" ($o[0] * $pct) "<=" 1.0 "%"
        $gone = Outline $empty $onAo $empty 30
        Check "... the measure sees figures gone (the crowd against the empty lab)" ($gone[0] * $pct) ">=" 90.0 "%"
        "##        {0,-66} {1:N1} % of the picture" -f "... the figures and their shadows cover", ($o[1] * $pct)
        $d = Changed $on $off $whole 8
        "##        {0,-66} {1:N2} % darker, {2:N2} % brighter (by over 8 of 255; mean luma {3:N1} against {4:N1})" -f "... shading against the skinned shader's", ($d[0] * $pct), ($d[1] * $pct), $d[2], $d[3]
        $v = Changed $viz $vizOff $whole 8
        Check "... the debug view colours the figures (against it with them drawn as before)" (($v[0] + $v[1]) * $pct) ">=" 3.0 "%"
        if ($on.Clu) {
            Check "... the GPU chose the clusters the CPU works out (difference, of the CPU's)" ([Math]::Abs($on.Clu.Clusters - $on.Clu.CpuClusters) / [Math]::Max($on.Clu.CpuClusters, 1)) "<=" 0.001
            Check "... no list ran out of room (overflow)" ([int]$on.Clu.Overflow) "<=" 0
            Check "... drawn coarser with distance: triangles drawn, of the copies' whole" ($on.Clu.Triangles / [Math]::Max($on.Clu.Full, 1) * $pct) "<=" 30.0 "%"
            "##        {0,-66} {1:N0} of {2:N0} triangles, {3} clusters; shadows {4:N0}" -f "... $view drawn", $on.Clu.Triangles, $on.Clu.Full, $on.Clu.Clusters, $on.Clu.ShadowTriangles
        } else { Check "... the game reports its cluster lists (## clusters line)" 0 ">=" 1 }
        Cost "the crowd as cluster geometry ($view)" $on $off
        "##        {0,-66} {1,9:N2} ms ({2:N2} with, {3:N2} without)" -f "... on the GPU", ($on.GpuMs - $off.GpuMs), $on.GpuMs, $off.GpuMs
    }
    # The bank against each figure posed by itself: the CPU's time a frame.
    $alone = Shot "crowd_wide" @{ LOCO_CROWD_SHARE = "0" } "10"
    $bank  = Shot "crowd_wide" @{} "10"
    if ($alone.Crowd -and $bank.Crowd) {
        "##        {0,-66} {1,9:N2} ms ({2:N2} with the bank, {3:N2} each by itself)" -f "posing 400 figures", ($bank.Crowd.PoseMs - $alone.Crowd.PoseMs), $bank.Crowd.PoseMs, $alone.Crowd.PoseMs
        Check "each posed by itself (LOCO_CROWD_SHARE=0): no bank" $alone.Crowd.Bank "<=" 0
        # Figures on one pose share its bones on the GPU too: handed over once a pose, not once a figure.
        if ($alone.Auto -and $bank.Auto) {
            Check "... the bank's bones handed to the GPU once a pose: of those each figure by itself hands" ($bank.Auto.Bones / [Math]::Max($alone.Auto.Bones, 1) * 100) "<=" 60.0 "%"
            "##        {0,-66} {1} matrices a frame with the bank, {2} each by itself" -f "... bones handed over", $bank.Auto.Bones, $alone.Auto.Bones
        }
    }
    # Off the path: the test level leaves it off (its characters drawn as before); on there
    # (SE_SKINNED_CLUSTERS=1) its 17 characters are made, the picture the same.
    $plain = Shot "gym_spawn" @{} "10"
    Check "the test level: no skinned mesh made unless asked" ([int]($null -ne $plain.Auto -and $plain.Auto.SkinnedMade -gt 0)) "<=" 0
    $asked = Shot "gym_spawn" @{ SE_SKINNED_CLUSTERS = "1" } "10"
    NoErrors $asked "gym_spawn, skinned meshes as clusters"
    if ($asked.Auto) { Check "... asked (SE_SKINNED_CLUSTERS=1): its characters placed as cluster geometry" $asked.Auto.SkinnedPlaced ">=" 17 }
    $g = Changed $asked $plain $whole 8
    Check "... the picture against them drawn as before, pixels changed by over 8 of 255" (($g[0] + $g[1]) * $pct) "<=" 1.5 "%"
    Cost "17 characters as cluster geometry (gym_spawn)" $asked $plain
}
"## ==== render checks: {0} passed, {1} failed ({2} pictures)" -f $script:passed, $script:failed, $script:shots.Count
if (-not $Keep) { Remove-Item $Out -Recurse -Force -ErrorAction SilentlyContinue }
if ($script:failed -gt 0) { exit 1 }
