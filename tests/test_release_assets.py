"""tools/release_assets.py: the PDF, the offline site zip (#108) and the lab handouts (#144) on every GitHub Release.

The PDF itself is tools/site_pdf.py's (it needs Chromium; the Pages job builds both downloads on every PR). Here: the
names, a zip that is the same for the same site, the size gate, nothing half-written on failure, and the wiring in
the workflows.
"""

import importlib.util
import re
import zipfile
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("release_assets", ROOT / "tools" / "release_assets.py")
assets = importlib.util.module_from_spec(spec)
spec.loader.exec_module(assets)


@pytest.fixture
def site(tmp_path):
    root = tmp_path / "site"
    (root / "01_configuration_space").mkdir(parents=True)
    (root / "index.html").write_text("<h1>home</h1>")
    (root / "01_configuration_space" / "index.html").write_text("<h1>01</h1>")
    (root / "search.json").write_text("{}")
    return root


@pytest.fixture
def small_sizes(monkeypatch):
    monkeypatch.setattr(assets, "SIZE_MB", {"pdf": (0, 1), "zip": (0, 1), "handouts": (0, 1)})


def fake_pdf(site, path, url):
    path.write_bytes(b"%PDF-1.7 fake " + url.encode())


def fake_handouts(folder):
    """Two "handouts" of two pages each, as tools/teaching_materials.py's write_handouts returns them."""
    pdfs = [folder / "lab01.pdf", folder / "lab02.pdf"]
    for pdf in pdfs:
        pdf.write_bytes(b"%PDF-1.7 << /Type /Pages >> << /Type /Page >> << /Type /Page >> " + pdf.stem.encode())
    return pdfs


def test_names_are_fixed_per_version():
    assert assets.file_names("1.3.0") == ("arm-planning-is-not-magic-1.3.0.pdf",
                                          "arm-planning-is-not-magic-1.3.0-site.zip",
                                          "arm-planning-is-not-magic-1.3.0-handouts.zip")


def test_the_zip_is_one_folder_with_instructions_and_the_same_bytes_every_time(site, tmp_path):
    (site / "link").symlink_to(site / "index.html")              # a link is never followed into the zip
    first, second = tmp_path / "a.zip", tmp_path / "b.zip"
    assets.write_zip(site, first, "1.3.0")
    (site / "index.html").touch()                                 # a newer mtime changes nothing
    assets.write_zip(site, second, "1.3.0")
    assert first.read_bytes() == second.read_bytes()
    with zipfile.ZipFile(first) as archive:
        names = archive.namelist()
        offline = archive.read("arm-planning-is-not-magic-1.3.0-site/OFFLINE.txt").decode()
    assert names == ["arm-planning-is-not-magic-1.3.0-site/" + n for n in
                     ("OFFLINE.txt", "01_configuration_space/index.html", "index.html", "search.json")]
    assert "python3 -m http.server 8000 --directory arm-planning-is-not-magic-1.3.0-site" in offline
    assert "open arm-planning-is-not-magic-1.3.0-site/index.html" in offline


def test_the_zips_pages_link_to_index_html_so_they_open_from_disk(site, tmp_path):
    """#121: a browser opens `./08_toppra/` from file:// as a folder listing; `./08_toppra/index.html` is the page."""
    (site / "index.html").write_text(
        '<a href="./01_configuration_space/">01</a> <a href="./01_configuration_space/#key-idea">key</a>'
        '<a href="./01_configuration_space/?q=1#x">q</a> <a href="#top">top</a> <a href="./search.json">s</a>'
        '<a href="https://example.org/a/">web</a> <a href="/root/">root</a> <a href="mailto:x@example.org">m</a>')
    (site / "01_configuration_space" / "index.html").write_text('<a href="./..">home</a> <a href=".">here</a>'
                                                               '<link rel="stylesheet" href="../assets/x.css">')
    assets.write_zip(site, tmp_path / "s.zip", "1.3.0")
    with zipfile.ZipFile(tmp_path / "s.zip") as archive:
        home = archive.read("arm-planning-is-not-magic-1.3.0-site/index.html").decode()
        ch01 = archive.read("arm-planning-is-not-magic-1.3.0-site/01_configuration_space/index.html").decode()
        assert archive.read("arm-planning-is-not-magic-1.3.0-site/search.json") == b"{}"      # only HTML changes
    assert home == ('<a href="./01_configuration_space/index.html">01</a> '
                    '<a href="./01_configuration_space/index.html#key-idea">key</a>'
                    '<a href="./01_configuration_space/index.html?q=1#x">q</a> <a href="#top">top</a> '
                    '<a href="./search.json">s</a><a href="https://example.org/a/">web</a> <a href="/root/">root</a> '
                    '<a href="mailto:x@example.org">m</a>')
    assert ch01 == ('<a href="./../index.html">home</a> <a href="./index.html">here</a>'
                    '<link rel="stylesheet" href="../assets/x.css">')


@pytest.mark.parametrize("version, url", [("1.3.1", "v1/"), ("2.0.0", "v2/"), ("dev", "dev/")])
def test_the_pdf_links_to_its_own_version_of_the_site(site, tmp_path, small_sizes, version, url):
    """#120: the PDF linked to unversioned pages, which the versioned site doesn't serve. A release's PDF now links to
    its major version's folder, which keeps serving that major version after the next one ships."""
    assets.build(site, tmp_path / "out", version, pdf_export=fake_pdf, handouts_export=fake_handouts)
    pdf = (tmp_path / "out" / assets.file_names(version)[0]).read_bytes()
    assert pdf.endswith(f" https://autonomics-labs.github.io/arm-planning-is-not-magic/{url}".encode())


def test_a_folder_without_a_built_site_is_refused(tmp_path):
    (tmp_path / "empty").mkdir()
    with pytest.raises(ValueError, match="no index.html"):
        assets.write_zip(tmp_path / "empty", tmp_path / "x.zip", "1.3.0")


def test_build_writes_all_three_files(site, tmp_path, small_sizes):
    sizes = assets.build(site, tmp_path / "out", "1.3.0", pdf_export=fake_pdf, handouts_export=fake_handouts)
    assert sorted(sizes) == sorted(assets.file_names("1.3.0"))
    assert sorted(p.name for p in (tmp_path / "out").iterdir()) == sorted(assets.file_names("1.3.0"))


def test_the_handouts_zip_lists_each_sheet_and_is_the_same_bytes_every_time(tmp_path):
    """#144: a teacher without Python downloads the printed handouts from the release."""
    folder = tmp_path / "printed"
    folder.mkdir()
    pdfs = fake_handouts(folder)
    first, second = tmp_path / "a.zip", tmp_path / "b.zip"
    assets.write_handouts_zip(pdfs, first, "1.4.2")
    assets.write_handouts_zip(pdfs, second, "1.4.2")
    assert first.read_bytes() == second.read_bytes()
    with zipfile.ZipFile(first) as archive:
        top = "arm-planning-is-not-magic-1.4.2-handouts/"
        assert archive.namelist() == [top + n for n in ("HANDOUTS.txt", "lab01.pdf", "lab02.pdf")]
        readme = archive.read(top + "HANDOUTS.txt").decode()
        assert archive.read(top + "lab02.pdf") == pdfs[1].read_bytes()
    assert "lab01.pdf  2 pages" in readme and "lab02.pdf  2 pages" in readme and "1.4.2" in readme
    assert "answers are not printed" in readme


def test_a_handout_longer_than_one_sheet_is_flagged_in_the_build_log(tmp_path, capsys):
    long = tmp_path / "lab10.pdf"
    long.write_bytes(b"%PDF-1.7" + b" << /Type /Page >>" * 3)
    assert assets.write_handouts_zip([long], tmp_path / "h.zip", "1.4.2") == {"lab10.pdf": 3}
    assert "::warning::lab10.pdf prints on 3 pages" in capsys.readouterr().out


def test_no_printed_handouts_stops_the_release(tmp_path):
    with pytest.raises(ValueError, match="no handouts"):
        assets.write_handouts_zip([], tmp_path / "h.zip", "1.4.2")


def test_a_file_out_of_its_size_range_stops_the_release_and_leaves_nothing(site, tmp_path):
    # The real ranges: a 13-byte "PDF" means a broken build, and nothing may be published.
    with pytest.raises(ValueError, match="outside 2-50 MB"):
        assets.build(site, tmp_path / "out", "1.3.0", pdf_export=fake_pdf, handouts_export=fake_handouts)
    assert list((tmp_path / "out").iterdir()) == []


@pytest.mark.parametrize("version", ["v1.3.0", "1.3", "1.3.0; rm -rf /", ""])
def test_the_version_must_be_a_plain_version(site, tmp_path, version):
    with pytest.raises(ValueError, match="version must look like"):
        assets.build(site, tmp_path / "out", version, pdf_export=fake_pdf, handouts_export=fake_handouts)


def test_the_pdf_prints_every_widget_as_its_figure():
    widgets = set()
    for source in (ROOT / "web" / "src").rglob("*.ts"):
        widgets |= set(re.findall(r'define\(\s*"([a-z0-9]+-[a-z0-9-]+)"', source.read_text()))
    listed = re.search(r"^WIDGETS = \((.*?)\)", (ROOT / "tools" / "site_pdf.py").read_text(), re.S | re.M).group(1)
    listed = set("".join(re.findall(r'"([^"]*)"', listed)).split(","))
    assert widgets and widgets <= listed, widgets - listed


def test_the_release_job_builds_and_attaches_both_files():
    post_merge = (ROOT / ".github" / "workflows" / "post-merge.yml").read_text()
    pages = (ROOT / ".github" / "workflows" / "pages.yml").read_text()
    assert 'python tools/site_prep.py --ref "v$VERSION"' in post_merge                  # links pinned to the tag
    assert 'python tools/release_assets.py site --version "$VERSION" --out release-assets' in post_merge
    assert "release-assets/" in post_merge and 'dist/* release-assets/*' in post_merge
    assert "python tools/release_assets.py site/dev --version dev" in pages              # every PR builds them too
    pins = {re.search(r'"playwright==([\d.]+)"', text).group(1) for text in (post_merge, pages)}
    assert len(pins) == 1, pins                                                          # one browser version


def test_the_kit_and_the_teaching_guide_point_teachers_at_the_handouts_download():
    """#144: a teacher on a Chromebook can't run the generator; the docs send them to the release's file."""
    suffix = assets.file_names("X")[2].removeprefix("arm-planning-is-not-magic-X")
    kit = (ROOT / "instructor" / "README.md").read_text()
    section = kit[kit.index("## 5. Lab handouts"):kit.index("## 6.")]
    assert f"arm-planning-is-not-magic-<version>{suffix}" in section and "/releases/latest" in section
    guide = (ROOT / "docs" / "teaching_guide.md").read_text()
    assert f"`{suffix}`" in guide and "/releases/latest" in guide
