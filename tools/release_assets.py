"""Write a release's downloads: the course as one PDF, and the course site as a zip to read offline (#108).

    python tools/release_assets.py site --version 1.3.0 --out release-assets

`site` is one built site, not the versioned one: `site_prep.py --ref v<version>`, `zensical build --strict`,
`site_post.py site`, so its GitHub and Colab links point at the release. It writes:

  arm-planning-is-not-magic-<version>.pdf        the whole course, printed by tools/site_pdf.py
  arm-planning-is-not-magic-<version>-site.zip   the site in one folder, with OFFLINE.txt on how to open it

The zip is the same, byte for byte, for the same site: sorted entries, fixed times and permissions. Each file must
fall in its SIZE_MB range, or nothing is written and the release job stops, so a broken build can't publish an empty
or a runaway download. Needs Playwright and Chromium for the PDF, like site_pdf.py.
"""

import argparse
import re
import sys
import zipfile
from pathlib import Path

NAME = "arm-planning-is-not-magic"
SIZE_MB = {"pdf": (2, 50), "zip": (2, 100)}       # measured for 1.3.0: PDF 6.6 MB, zip 6.9 MB
ZIP_TIME = (1980, 1, 1, 0, 0, 0)                  # the earliest time a zip can hold: no build time leaks in
VERSION = re.compile(r"\d+\.\d+\.\d+|dev")
OFFLINE = """Arm Planning Is Not Magic {version}: the course website, to read offline.

Browsers don't run the interactive widgets or the search from pages opened as files, so serve this folder:

    python3 -m http.server 8000 --directory {folder}

and open http://localhost:8000/ in your browser. Everything the pages need is in the folder: the chapters,
figures, math, widgets and search. Links to GitHub, to Colab and to the browser notebooks (/lite/) go online.

The course online: https://autonomics-labs.github.io/arm-planning-is-not-magic/
"""


def file_names(version: str) -> tuple[str, str]:
    """The PDF's and the zip's file names for `version`, the same on every release."""
    return f"{NAME}-{version}.pdf", f"{NAME}-{version}-site.zip"


def write_zip(site: Path, out: Path, version: str) -> None:
    """Zip `site` under one top-level folder, with OFFLINE.txt, so the same site gives the same bytes."""
    folder = f"{NAME}-{version}-site"
    files = sorted(p for p in site.rglob("*") if p.is_file() and not p.is_symlink())
    if not (site / "index.html").is_file():
        raise ValueError(f"{site} has no index.html: build the site first")
    with zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED, compresslevel=9) as archive:
        def add(name: str, data: bytes) -> None:
            info = zipfile.ZipInfo(f"{folder}/{name}", date_time=ZIP_TIME)
            info.create_system = 3                       # Unix, so external_attr means the same everywhere
            info.external_attr = 0o644 << 16
            info.compress_type = zipfile.ZIP_DEFLATED
            archive.writestr(info, data)

        add("OFFLINE.txt", OFFLINE.format(version=version, folder=folder).encode())
        for path in files:
            add(path.relative_to(site).as_posix(), path.read_bytes())


def check_size(path: Path, kind: str) -> float:
    """Return `path`'s size in MB, or raise if it is outside SIZE_MB[kind]."""
    low, high = SIZE_MB[kind]
    size = path.stat().st_size / 1e6
    if not low <= size <= high:
        raise ValueError(f"{path.name} is {size:.2f} MB, outside {low}-{high} MB: is the build broken?")
    return size


def print_pdf(site: Path, path: Path) -> None:
    """The course as one PDF, by tools/site_pdf.py (imported here: it needs Playwright)."""
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import site_pdf
    site_pdf.export(site, path, site_pdf.SITE_URL, site_pdf.ROOT / "mkdocs.yml")


def build(site: Path, out: Path, version: str, pdf_export=print_pdf) -> dict:
    """Write both downloads into `out`; return {file name: size in MB}. `pdf_export(site, path)` writes the PDF."""
    if not VERSION.fullmatch(version):
        raise ValueError(f"version must look like 1.3.0 (or be 'dev'), not {version!r}")
    pdf_name, zip_name = file_names(version)
    out.mkdir(parents=True, exist_ok=True)
    staged = {kind: out / f".{name}.partial" for kind, name in (("pdf", pdf_name), ("zip", zip_name))}
    try:
        pdf_export(site, staged["pdf"])
        write_zip(site, staged["zip"], version)
        sizes = {name: check_size(staged[kind], kind) for kind, name in (("pdf", pdf_name), ("zip", zip_name))}
        staged["pdf"].replace(out / pdf_name)
        staged["zip"].replace(out / zip_name)
        return sizes
    finally:
        for path in staged.values():
            path.unlink(missing_ok=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("site", type=Path, help="a built single site (site_prep, zensical build, site_post)")
    parser.add_argument("--version", required=True, help="the release's version, e.g. 1.3.0")
    parser.add_argument("--out", type=Path, default=Path("release-assets"), help="folder to write the files into")
    args = parser.parse_args()
    try:
        sizes = build(args.site, args.out, args.version)
    except ValueError as exc:
        parser.exit(1, f"release_assets: {exc}\n")
    for name, size in sizes.items():
        print(f"{args.out / name}: {size:.2f} MB")


if __name__ == "__main__":
    main()
