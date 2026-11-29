# Builds labelled contact sheets from the gallery captures.
#   python scripts/contact_sheet.py <captures dir> <output dir> [columns] [per sheet]
import os
import sys

from PIL import Image, ImageDraw, ImageFont


def main():
    src, out = sys.argv[1], sys.argv[2]
    cols = int(sys.argv[3]) if len(sys.argv) > 3 else 4
    per_sheet = int(sys.argv[4]) if len(sys.argv) > 4 else 12
    os.makedirs(out, exist_ok=True)
    files = sorted(f for f in os.listdir(src) if f.lower().endswith(".png"))
    if not files:
        print("no captures in", src)
        return 1
    cell_w, cell_h, label_h = 640, 360, 30
    try:
        font = ImageFont.truetype("segoeui.ttf", 20)
    except OSError:
        font = ImageFont.load_default()
    sheets = []
    for start in range(0, len(files), per_sheet):
        chunk = files[start:start + per_sheet]
        rows = (len(chunk) + cols - 1) // cols
        sheet = Image.new("RGB", (cols * cell_w, rows * (cell_h + label_h)), (18, 18, 20))
        draw = ImageDraw.Draw(sheet)
        for i, name in enumerate(chunk):
            img = Image.open(os.path.join(src, name)).convert("RGB").resize((cell_w, cell_h), Image.LANCZOS)
            x, y = (i % cols) * cell_w, (i // cols) * (cell_h + label_h)
            sheet.paste(img, (x, y + label_h))
            label = os.path.splitext(name)[0].replace("_", " ")
            draw.text((x + 8, y + 3), label, fill=(235, 235, 235), font=font)
        path = os.path.join(out, "poses_%02d.jpg" % (len(sheets) + 1))
        sheet.save(path, quality=88)
        sheets.append(path)
        print(path)
    return 0


if __name__ == "__main__":
    sys.exit(main())
