"""Distribution statistics of 8-bit sRGB images (photos or post-tonemap captures).

python -I imgstats.py a.png b.jpg ... [--width 1024] [--csv out.csv]
Every image is resized to the same width first: spectrum, noise and local
contrast depend on scale.
"""
import argparse, csv, math, sys
import numpy as np
from PIL import Image

REC709 = np.array([0.2126, 0.7152, 0.0722])
SRGB_TO_XYZ = np.array([[0.4124, 0.3576, 0.1805],
                        [0.2126, 0.7152, 0.0722],
                        [0.0193, 0.1192, 0.9505]])


def to_linear(c):
    return np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4)


def load(path, width):
    im = Image.open(path).convert("RGB")
    if width and im.width != width:
        im = im.resize((width, round(im.height * width / im.width)), Image.LANCZOS)
    return np.asarray(im, dtype=np.float64) / 255.0


def spectrum(luma):
    n = min(luma.shape)
    y = luma[:n, :n] - luma[:n, :n].mean()
    win = np.outer(np.hanning(n), np.hanning(n))
    p = np.abs(np.fft.fftshift(np.fft.fft2(y * win))) ** 2
    yy, xx = np.indices(p.shape)
    r = np.hypot(xx - n // 2, yy - n // 2).astype(int)
    prof = np.bincount(r.ravel(), p.ravel()) / np.maximum(np.bincount(r.ravel()), 1)
    k = np.arange(len(prof)) / n                      # cycles per pixel
    fit = (k >= 8 / n) & (k <= 0.25)
    slope = np.polyfit(np.log(k[fit]), np.log(prof[fit]), 1)[0]
    high = prof[(k > 0.25) & (k <= 0.5)].sum() / prof[(k >= 1 / n) & (k <= 0.5)].sum()
    return slope, high


def noise_sigma(luma):
    # Immerkaer 1996 kernel; median makes it ignore edges. Result in 8-bit codes.
    k = np.array([[1, -2, 1], [-2, 4, -2], [1, -2, 1]])
    h, w = luma.shape
    s = sum(k[i, j] * luma[i:h - 2 + i, j:w - 2 + j] for i in range(3) for j in range(3))
    return 1.4826 * np.median(np.abs(s)) / 6 * 255


def cct_mccamy(rgb_lin):
    x_, y_, z_ = SRGB_TO_XYZ @ rgb_lin
    x, y = x_ / (x_ + y_ + z_), y_ / (x_ + y_ + z_)
    n = (x - 0.3320) / (0.1858 - y)
    return 449 * n ** 3 + 3525 * n ** 2 + 6823.3 * n + 5520.33


def stats(path, width):
    c = load(path, width)                             # sRGB codes 0..1
    lin = to_linear(c)
    Y = lin @ REC709                                  # relative luminance
    luma = c @ REC709                                 # Y' (code values)
    p1, p50, p99 = np.percentile(Y, [1, 50, 99])
    floor = to_linear(np.array(1 / 255))              # smallest non-zero code
    h, w = luma.shape
    b = 32
    blocks = luma[:h // b * b, :w // b * b].reshape(h // b, b, w // b, b)
    rg = (c[..., 0] - c[..., 1]) * 255
    yb = (0.5 * (c[..., 0] + c[..., 1]) - c[..., 2]) * 255
    mx, mn = c.max(-1), c.min(-1)
    sat = np.where(mx > 0.02, (mx - mn) / np.maximum(mx, 1e-6), 0)
    slope, high = spectrum(luma)
    mean_lin = lin.reshape(-1, 3).mean(0)
    return {
        "image": path.replace("\\", "/").split("/")[-1],
        "luma_mean": luma.mean() * 255,
        "logavg_Y": math.exp(np.log(Y + 1e-4).mean()),
        "Y_p1": p1, "Y_p50": p50, "Y_p99": p99,
        "stops_p1_p99": math.log2(max(p99, floor) / max(p1, floor)),
        "clip_hi_%": 100 * (c.max(-1) >= 254 / 255).mean(),
        "crush_%": 100 * (c.max(-1) <= 3 / 255).mean(),
        "dark_%": 100 * (luma < 0.03).mean(),         # same test as GameLayer::SampleImage
        "bright_%": 100 * (luma > 0.97).mean(),
        "rms_contrast": luma.std(),
        "local_contrast": blocks.std(axis=(1, 3)).mean(),
        "colourfulness": math.hypot(rg.std(), yb.std()) + 0.3 * math.hypot(rg.mean(), yb.mean()),
        "sat_mean": sat.mean(), "sat_p90": np.percentile(sat, 90),
        "R/G": mean_lin[0] / mean_lin[1], "B/G": mean_lin[2] / mean_lin[1],
        "cct_greyworld": cct_mccamy(mean_lin),
        "psd_slope": slope, "hf_power_%": 100 * high,
        "noise_codes": noise_sigma(luma),
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("images", nargs="+")
    ap.add_argument("--width", type=int, default=1024)
    ap.add_argument("--csv")
    a = ap.parse_args()
    rows = [stats(p, a.width) for p in a.images]
    keys = list(rows[0])
    sys.stdout.write("\t".join(keys) + "\n")
    for r in rows:
        sys.stdout.write("\t".join(r[k] if k == "image" else f"{r[k]:.3g}" for k in keys) + "\n")
    if a.csv:
        with open(a.csv, "w", newline="") as f:
            wr = csv.DictWriter(f, keys)
            wr.writeheader()
            wr.writerows(rows)


if __name__ == "__main__":
    main()
