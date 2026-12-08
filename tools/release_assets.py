"""Write a release's downloads: the course as one PDF, the course site as a zip to read offline (#108), and the
lab handouts to print (#144).

    python tools/release_assets.py site --version 1.3.0 --out release-assets

`site` is one built site, not the versioned one: `site_prep.py --ref v<version>`, `zensical build --strict`,
`site_post.py site`, so its GitHub and Colab links point at the release. It writes:

  arm-planning-is-not-magic-<version>.pdf        the whole course, printed by tools/site_pdf.py
  arm-planning-is-not-magic-<version>-site.zip   the site in one folder, with OFFLINE.txt on how to open it
  arm-planning-is-not-magic-<version>-handouts.zip  lab01.pdf ... one A4 sheet per chapter, by tools/teaching_materials.py

The PDF's links to the course site point at the release's own version folder (/v1/ for 1.x, /dev/ for dev), which
stays online after later releases. In the zip, links between pages name their index.html, so the pages also open
straight from disk. The zips are the same, byte for byte, for the same files: sorted entries, fixed times and permissions.
The handouts are printed from this checkout's chapters, the ones the release tags. Each file must
fall in its SIZE_MB range, or nothing is written and the release job stops, so a broken build can't publish an empty
or a runaway download. Needs Playwright and Chromium for the PDFs, like site_pdf.py.
"""

import argparse
import re
import sys
import tempfile
import zipfile
from pathlib import Path

NAME = "arm-planning-is-not-magic"
SIZE_MB = {"pdf": (2, 50), "zip": (2, 100),      # measured for 1.3.0: PDF 6.6 MB, zip 6.9 MB
           "handouts": (0.2, 20)}                   # measured for 1.4.2: 0.9 MB (11 sheets)
ZIP_TIME = (1980, 1, 1, 0, 0, 0)                  # the earliest time a zip can hold: no build time leaks in
VERSION = re.compile(r"\d+\.\d+\.\d+|dev")
SITE_URL = "https://autonomics-labs.github.io/arm-planning-is-not-magic/"
OFFLINE = """Arm Planning Is Not Magic {version}: the course website, to read offline.

To read, open {folder}/index.html in your browser: the chapters, figures and math work from disk.
Browsers don't run the interactive widgets or the search from pages opened as files; for those, serve this folder:

    python3 -m http.server 8000 --directory {folder}

and open http://localhost:8000/ in your browser. Everything the pages need is in the folder: the chapters,
figures, math, widgets and search. Links to GitHub, to Colab and to the browser notebooks (/lite/) go online.

The course online: https://autonomics-labs.github.io/arm-planning-is-not-magic/
"""


HANDOUTS = """Arm Planning Is Not Magic {version}: the lab handouts, to print.

One A4 sheet per chapter (two pages: print double-sided):
{pages}

Front: the goals, a two-minute machine check, and each "Break it" experiment as: what to change, my prediction
(written before running), what I saw. Back: the "Check your understanding" questions with room to answer, and the
exercises. The answers are not printed: they are in the chapter. Collect the sheets: they are the teaching guide's
prediction journal, on paper.

Made from this release's chapters by tools/teaching_materials.py (instructor/README.md, section 5). Free to copy for
teaching (MIT); please keep each sheet's footer line.
"""


def file_names(version: str) -> tuple[str, str, str]:
    """The PDF's, the site zip's and the handouts zip's file names for `version`, the same on every release."""
    return f"{NAME}-{version}.pdf", f"{NAME}-{version}-site.zip", f"{NAME}-{version}-handouts.zip"


def site_url(version: str) -> str:
    """Where the PDF's links to the site go: the release's own major version folder (/v1/ for 1.3.0), which keeps
    serving 1.x after 2.0 ships, or /dev/ for a dev build."""
    return SITE_URL + ("dev/" if version == "dev" else f"v{version.split('.')[0]}/")


HREF = re.compile(r'href="([^"]*)"')


def file_links(html: str) -> str:
    """Point links to a folder (`./08_toppra/`, `./..`) at its index.html, which a browser opens from disk (file://),
    where it would show a folder instead. Anchors and queries stay; absolute, root and file links are untouched."""
    def to_file(match: re.Match) -> str:
        path, tail = re.fullmatch(r"([^?#]*)(.*)", match.group(1)).groups()
        if not path or re.match(r"[a-zA-Z][\w+.-]*:|/", path):
            return match.group(0)
        if path.endswith("/"):
            path += "index.html"
        elif path.rsplit("/", 1)[-1] in (".", ".."):
            path += "/index.html"
        else:
            return match.group(0)
        return f'href="{path}{tail}"'
    return HREF.sub(to_file, html)


def reproducible_zip(out: Path, folder: str, entries) -> None:
    """Write (name, bytes) `entries`, in order, under one top-level `folder`: the same entries give the same bytes."""
    with zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED, compresslevel=9) as archive:
        for name, data in entries:
            info = zipfile.ZipInfo(f"{folder}/{name}", date_time=ZIP_TIME)
            info.create_system = 3                       # Unix, so external_attr means the same everywhere
            info.external_attr = 0o644 << 16
            info.compress_type = zipfile.ZIP_DEFLATED
            archive.writestr(info, data)


def write_zip(site: Path, out: Path, version: str) -> None:
    """Zip `site` under one top-level folder, with OFFLINE.txt, so the same site gives the same bytes."""
    folder = f"{NAME}-{version}-site"
    files = sorted(p for p in site.rglob("*") if p.is_file() and not p.is_symlink())
    if not (site / "index.html").is_file():
        raise ValueError(f"{site} has no index.html: build the site first")

    def entries():
        yield "OFFLINE.txt", OFFLINE.format(version=version, folder=folder).encode()
        for path in files:
            data = path.read_bytes()
            if path.suffix == ".html":
                data = file_links(data.decode("utf-8")).encode("utf-8")
            yield path.relative_to(site).as_posix(), data

    reproducible_zip(out, folder, entries())


PDF_PAGE = re.compile(rb"/Type\s*/Page(?![a-zA-Z])")


def write_handouts_zip(pdfs: list, out: Path, version: str) -> dict:
    """Zip the handout PDFs (lab01.pdf ...) with HANDOUTS.txt, which lists each sheet and its page count. Returns
    {file name: pages}; a sheet that isn't two pages (one double-sided A4 sheet) gets a warning in the build log."""
    if not pdfs:
        raise ValueError("no handouts were printed")
    counts = {pdf.name: len(PDF_PAGE.findall(pdf.read_bytes())) for pdf in pdfs}
    for name, n in counts.items():
        if n != 2:
            print(f"::warning::{name} prints on {n} pages, not one double-sided sheet: its chapter's experiments "
                  f"or quiz outgrew the handout (tools/teaching_materials.py)")
    pages = "\n".join(f"  {name}  {n} pages" for name, n in counts.items())
    readme = HANDOUTS.format(version=version, pages=pages).encode()
    reproducible_zip(out, f"{NAME}-{version}-handouts",
                     [("HANDOUTS.txt", readme)] + [(pdf.name, pdf.read_bytes()) for pdf in pdfs])
    return counts


def check_size(path: Path, kind: str) -> float:
    """Return `path`'s size in MB, or raise if it is outside SIZE_MB[kind]."""
    low, high = SIZE_MB[kind]
    size = path.stat().st_size / 1e6
    if not low <= size <= high:
        raise ValueError(f"{path.name} is {size:.2f} MB, outside {low}-{high} MB: is the build broken?")
    return size


def print_pdf(site: Path, path: Path, url: str) -> None:
    """The course as one PDF, by tools/site_pdf.py (imported here: it needs Playwright), its site links under `url`."""
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import site_pdf
    site_pdf.export(site, path, url, site_pdf.ROOT / "mkdocs.yml")


def print_handouts(folder: Path) -> list:
    """Every chapter's handout as a PDF in `folder`, by tools/teaching_materials.py (it needs Playwright too)."""
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import teaching_materials
    return teaching_materials.write_handouts(folder, pdf=True)


def build(site: Path, out: Path, version: str, pdf_export=print_pdf, handouts_export=print_handouts) -> dict:
    """Write the three downloads into `out`; return {file name: size in MB}. `pdf_export(site, path, url)` writes the
    course PDF, `handouts_export(folder)` prints the handout PDFs into `folder` and returns them."""
    if not VERSION.fullmatch(version):
        raise ValueError(f"version must look like 1.3.0 (or be 'dev'), not {version!r}")
    names = dict(zip(("pdf", "zip", "handouts"), file_names(version)))
    out.mkdir(parents=True, exist_ok=True)
    staged = {kind: out / f".{name}.partial" for kind, name in names.items()}
    try:
        pdf_export(site, staged["pdf"], site_url(version))
        write_zip(site, staged["zip"], version)
        with tempfile.TemporaryDirectory() as tmp:
            write_handouts_zip(handouts_export(Path(tmp)), staged["handouts"], version)
        sizes = {names[kind]: check_size(staged[kind], kind) for kind in names}
        for kind, name in names.items():
            staged[kind].replace(out / name)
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
