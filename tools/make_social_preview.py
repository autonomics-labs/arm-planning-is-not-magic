"""Make docs/assets/social-preview.png: the 1280x640 card GitHub shows when the repo is shared.

    python tools/make_social_preview.py            # from docs/assets/start_here_meshcat.png
    python tools/make_social_preview.py --source docs/assets/hero.gif --frame 40

Left: repo name, one-line pitch, what's inside. Right: a real Meshcat frame of the README hero (demo 00's
problem): the UR5 reaching over the obstacles. Fonts are matplotlib's bundled DejaVu Sans, so the output looks the
same on every machine. Upload it under Settings -> General -> Social preview.
"""

import argparse
import sys
from pathlib import Path

from matplotlib import font_manager
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
WIDTH, HEIGHT = 1280, 640
PANEL = 640                      # width of the text panel on the left
MARGIN = 56                      # GitHub crops a little at small sizes: keep text clear of the edges
BACKGROUND = (15, 23, 42)        # slate-900
TITLE = (248, 250, 252)
BODY = (203, 213, 225)
ACCENT = (56, 189, 248)          # sky-400, matches the widgets' accent in dark mode


def font(size: int, bold: bool = False) -> ImageFont.FreeTypeFont:
    path = font_manager.findfont(font_manager.FontProperties(family="DejaVu Sans",
                                                             weight="bold" if bold else "normal"))
    return ImageFont.truetype(path, size)


def frame(source: Path, index: int) -> Image.Image:
    """One frame of the GIF (or the image itself), scaled to fill the right half and center-cropped."""
    image = Image.open(source)
    if getattr(image, "n_frames", 1) > 1:
        image.seek(min(index, image.n_frames - 1))
    image = image.convert("RGB")
    box_w, box_h = WIDTH - PANEL, HEIGHT
    scale = max(box_w / image.width, box_h / image.height)
    image = image.resize((round(image.width * scale), round(image.height * scale)), Image.LANCZOS)
    left = (image.width - box_w) // 2
    top = (image.height - box_h) // 2
    return image.crop((left, top, left + box_w, top + box_h))


def make(source: Path, index: int, out: Path) -> None:
    card = Image.new("RGB", (WIDTH, HEIGHT), BACKGROUND)
    card.paste(frame(source, index), (PANEL, 0))
    draw = ImageDraw.Draw(card)

    y = MARGIN + 24
    for line in ["Arm Planning", "Is Not Magic"]:
        draw.text((MARGIN, y), line, font=font(64, bold=True), fill=TITLE)
        y += 74
    y += 18
    draw.rectangle((MARGIN, y, MARGIN + 72, y + 6), fill=ACCENT)
    y += 30
    for line in ["Robot arm motion planning", "from first principles."]:
        draw.text((MARGIN, y), line, font=font(34), fill=TITLE)
        y += 44
    y += 22
    for line in ["C-space · IK · collisions · RRT/PRM", "smoothing · TOPP-RA · Ruckig", "",
                 "Runnable demos, notebooks and", "auto-checked exercises"]:
        draw.text((MARGIN, y), line, font=font(25), fill=BODY)
        y += 34 if line else 14
    draw.text((MARGIN, HEIGHT - MARGIN - 26), "github.com/autonomics-labs/arm-planning-is-not-magic",
              font=font(19), fill=ACCENT)
    from tools.optimize_images import optimize_file, previous_bytes
    previous = previous_bytes(out)
    card.save(out)
    optimize_file(out, previous)  # as the optimize-images hook would; an unchanged card stays byte-equal
    print(f"Wrote {out} ({WIDTH}x{HEIGHT}) from {source.name}" + (f" frame {index}" if source.suffix == ".gif" else ""))


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--source", type=Path, default=ROOT / "docs/assets/start_here_meshcat.png")
    parser.add_argument("--frame", type=int, default=60, help="which frame, when --source is a GIF")
    parser.add_argument("--out", type=Path, default=ROOT / "docs/assets/social-preview.png")
    args = parser.parse_args()
    make(args.source, args.frame, args.out)


if __name__ == "__main__":
    main()
