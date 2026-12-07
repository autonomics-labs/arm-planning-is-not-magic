"""Lossless optimisation of the course's PNGs and notebook plots (run as a pre-commit hook).

    python tools/optimize_images.py FILE...          # what pre-commit runs on the staged .png / .ipynb files
    python tools/optimize_images.py --check FILE...  # exit 1 if any file would shrink; writes nothing

PNGs and plot outputs are most of the bytes every clone downloads, and git keeps every version for good, so each
image is squeezed once, when it is committed. oxipng re-encodes it WITHOUT changing what it is: the same
pixels, colour type (RGBA stays RGBA: make_figures --check and tests/test_make_figures.py compare channels) and bit
depth. A result is kept only if it is smaller and decodes to the identical image. In a notebook only the base64 of
each image/png output changes; the rest of the JSON stays byte-for-byte the same.

Needs `pip install pyoxipng pillow` (pre-commit installs them for the hook).
"""

import argparse
import base64
import io
import json
import sys
from pathlib import Path

import oxipng
from PIL import Image

# Keep the image exactly as it is (no colour-type, bit-depth, palette or grayscale reductions); only the
# compression changes. Level 2 + libdeflater: on the course figures about 12 % smaller in ~1.4 s of CPU per figure.
# Level 4 saves 1 % more for 3.5x the time; zopfli about 2 % more for minutes per figure, which would stall commits.
OXIPNG_OPTIONS = dict(level=2, deflate=oxipng.Deflaters.libdeflater(12), color_type_reduction=False,
                      bit_depth_reduction=False, palette_reduction=False, grayscale_reduction=False)


def _same_image(a: bytes, b: bytes) -> bool:
    x, y = Image.open(io.BytesIO(a)), Image.open(io.BytesIO(b))
    return (x.mode, x.size) == (y.mode, y.size) and x.tobytes() == y.tobytes()


def optimize_png(data: bytes) -> bytes:
    """The smaller of `data` and its lossless re-encode."""
    smaller = oxipng.optimize_from_memory(data, **OXIPNG_OPTIONS)
    return smaller if len(smaller) < len(data) and _same_image(data, smaller) else data


def optimize_notebook(text: str) -> str:
    """`text` with every image/png output re-encoded; everything else unchanged."""
    for cell in json.loads(text)["cells"]:
        for output in cell.get("outputs", []):
            encoded = output.get("data", {}).get("image/png")
            if not encoded:
                continue
            encoded = "".join(encoded) if isinstance(encoded, list) else encoded
            old = encoded.rstrip("\n")
            new = base64.b64encode(optimize_png(base64.b64decode(old))).decode()
            if new != old and text.count(old) == 1:
                text = text.replace(old, new)
    return text


def optimized(path: Path) -> tuple[bytes, bytes]:
    """(current bytes, optimised bytes) of one .png or .ipynb file."""
    before = path.read_bytes()
    if path.suffix == ".ipynb":
        return before, optimize_notebook(before.decode("utf-8")).encode("utf-8")
    return before, optimize_png(before)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("files", nargs="*", type=Path)
    parser.add_argument("--check", action="store_true", help="only report; exit 1 if a file would shrink")
    args = parser.parse_args(argv)
    would_change = 0
    for path in args.files:
        if path.suffix not in (".png", ".ipynb") or not path.is_file():
            continue
        before, after = optimized(path)
        if after == before:
            continue
        would_change += 1
        print(f"{path}: {len(before) / 1024:.1f} -> {len(after) / 1024:.1f} kB" + ("" if args.check else " (rewritten)"))
        if not args.check:
            path.write_bytes(after)
    # pre-commit fails the commit when a hook rewrites a file, so the author re-adds the smaller file.
    return 1 if args.check and would_change else 0


if __name__ == "__main__":
    sys.exit(main())
