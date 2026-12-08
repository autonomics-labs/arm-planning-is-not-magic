"""Tests for the multi-version docs build (tools/versioned_site.py and E3 integrations)."""

import importlib.util
import json
import shutil
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]


def _load(name):
    spec = importlib.util.spec_from_file_location(name, ROOT / "tools" / f"{name}.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


vs = _load("versioned_site")
prep = _load("site_prep")


def test_select_versions_keeps_latest_per_major_and_ignores_v0():
    tags = ["v0.9.0", "v1.0.0", "v1.1.0", "v1.1.1", "v1.2.0", "v2.0.0-rc1", "notes"]
    targets = vs.select_versions(tags)
    assert [(t["version"], t["ref"], t["aliases"]) for t in targets] == [
        ("v1", "v1.2.0", ["latest"]),
        ("dev", "HEAD", []),
    ]
    assert vs.default_version(targets) == "v1"

    two_majors = vs.select_versions(tags + ["v2.0.0", "v2.1.0"], tag_ref="v2.1.0", dev_ref="origin/master")
    assert [(t["version"], t["ref"], t["aliases"], t["is_current"]) for t in two_majors] == [
        ("v2", "v2.1.0", ["latest"], False),
        ("v1", "v1.2.0", [], False),
        ("dev", "origin/master", [], False),
    ]
    assert vs.default_version(two_majors) == "v2"


def test_select_versions_falls_back_to_dev_when_no_v1_tag_exists():
    targets = vs.select_versions(["v0.9.0"])
    assert [(t["version"], t["aliases"]) for t in targets] == [("dev", ["latest"])]
    assert vs.default_version(targets) == "dev"


def test_versions_json_and_redirects():
    targets = vs.select_versions(["v1.1.1"])
    parsed = json.loads(vs.versions_json(targets))
    assert parsed == [
        {"version": "v1", "title": "v1 (1.1.1)", "aliases": ["latest"]},
        {"version": "dev", "title": "dev (master)", "aliases": []},
    ]
    html = vs.redirect_html("v1/")
    assert 'url=v1/"' in html and '"v1/" + location.search + location.hash' in html


def test_a_missing_path_gets_the_latest_releases_404_page(tmp_path):
    """GitHub Pages serves the root 404.html for any missing path: it is the latest release's, links absolute."""
    stage = tmp_path / "site"
    (stage / "v1").mkdir(parents=True)
    (stage / "v1" / "404.html").write_text('<a href="/repo/v1/">Home</a>', encoding="utf-8")
    assert vs.root_404(stage, "v1")
    assert (stage / "404.html").read_text(encoding="utf-8") == '<a href="/repo/v1/">Home</a>'
    assert not vs.root_404(stage, "dev")                     # no 404 page in that version: nothing copied


def test_prepare_config_sets_versioned_site_url_and_handles_pre_e1(tmp_path):
    pre_cfg = tmp_path / "mkdocs.yml"
    pre_cfg.write_text(
        "site_name: Demo\n"
        "site_url: https://example.org/repo/\n"
        "docs_dir: docs\n"
        "hooks:\n  - tools/mkdocs_hooks.py\n"
        "plugins:\n  - search\n  - mkdocs-jupyter:\n      include: ['notebooks/*.ipynb']\n"
        "nav:\n  - Home: index.md\n  - NB: notebooks/01_x.ipynb\n",
        encoding="utf-8",
    )
    out_cfg = tmp_path / "mkdocs.versioned.yml"
    vs.prepare_config(pre_cfg, out_cfg, "v1", site_url_base="https://example.org/repo/", pre_e1=True)
    data = yaml.safe_load(out_cfg.read_text(encoding="utf-8"))
    assert data["site_url"] == "https://example.org/repo/v1/"
    assert data["extra"]["version"] == {"provider": "mike", "default": "latest"}
    assert data["docs_dir"] == "build/site-src"
    assert "hooks" not in data
    assert data["plugins"] == ["search"]
    assert data["nav"] == [{"Home": "index.md"}, {"NB": "notebooks/01_x.md"}]


def test_site_prep_pins_colab_badges_repo_links_and_pip_installs_for_tags():
    sample = (
        "[code](../core/robot_model.py) "
        "[Colab](https://colab.research.google.com/github/autonomics-labs/arm-planning-is-not-magic/blob/master/notebooks/01_configuration_space.ipynb)\n"
        '%pip install -q "arm-planning-is-not-magic @ git+https://github.com/autonomics-labs/arm-planning-is-not-magic.git"\n'
        "git clone https://github.com/autonomics-labs/arm-planning-is-not-magic.git\n"
        "git clone https://github.com/autonomics-labs/arm-planning-is-not-magic.git && cd arm-planning-is-not-magic\n"
    )
    master_out = prep.adapt(sample, "01_configuration_space.md", ref="master", root=ROOT)
    assert "/blob/master/core/robot_model.py" in master_out
    assert "/blob/master/notebooks/01_configuration_space.ipynb" in master_out
    assert "arm-planning-is-not-magic.git\"" in master_out
    assert master_out.count("git clone https://github.com/autonomics-labs/arm-planning-is-not-magic.git\n") == 1

    tag_out = prep.adapt(sample, "01_configuration_space.md", ref="v1.2.0", root=ROOT)
    assert "/blob/v1.2.0/core/robot_model.py" in tag_out
    assert "/blob/v1.2.0/notebooks/01_configuration_space.ipynb" in tag_out
    assert 'arm-planning-is-not-magic.git@v1.2.0"' in tag_out
    # A clone URL takes no `@ref` (#140): it clones the release's tag instead, and a second build doesn't add another.
    assert "magic.git@v1.2.0\n" not in tag_out and "magic.git@v1.2.0 " not in tag_out
    clone = "git clone --branch v1.2.0 https://github.com/autonomics-labs/arm-planning-is-not-magic.git"
    assert tag_out.count(clone + "\n") == 1 and tag_out.count(clone + " && cd") == 1
    assert prep._pin_ref(tag_out, "v1.2.0") == tag_out


def test_mkdocs_yml_and_pages_workflow_are_wired_for_versioned_docs():
    cfg = yaml.safe_load((ROOT / "mkdocs.yml").read_text(encoding="utf-8"))
    assert "version" not in (cfg.get("extra") or {})   # a single build has no versions.json to fetch

    workflow = yaml.safe_load((ROOT / ".github" / "workflows" / "pages.yml").read_text(encoding="utf-8"))
    # PyYAML parses bare `on:` as boolean True
    triggers = workflow[True]
    assert triggers["push"]["branches"] == ["master"]
    assert "tags" not in triggers["push"]               # a tag pushed with GITHUB_TOKEN triggers nothing
    assert "workflow_dispatch" in triggers              # Post-Merge starts the deploy after a release
    assert workflow["jobs"]["deploy"]["if"] == "github.event_name != 'pull_request' && github.ref == 'refs/heads/master'"
    assert workflow["concurrency"]["group"].endswith("|| 'deploy' }}")  # deploys queue, none runs twice at once
    assert workflow["concurrency"]["cancel-in-progress"] == "${{ github.event_name == 'pull_request' }}"

    # After it creates the tag, Post-Merge rebuilds the site on master, so /v1/ is the new release (after 1.3.0's
    # merge, /v1/ showed 1.2.2 until a manual run).
    post_merge = yaml.safe_load((ROOT / ".github" / "workflows" / "post-merge.yml").read_text(encoding="utf-8"))
    release = post_merge["jobs"]["release"]
    assert release["permissions"]["actions"] == "write"
    runs = [step.get("run", "") for step in release["steps"]]
    create = next(i for i, run in enumerate(runs) if "gh release create" in run)
    dispatch = next(i for i, run in enumerate(runs) if "gh workflow run pages.yml" in run)
    assert create < dispatch and "--ref master" in runs[dispatch]

    steps_run = "\n".join(s.get("run", "") for s in workflow["jobs"]["site"]["steps"])
    assert "tools/versioned_site.py" in steps_run
    assert "tools/site_smoke.py site --expect-widgets" in steps_run
    assert "tools/search_eval.py site/dev" in steps_run
    assert "tools/site_budget.py site --prefix dev/" in steps_run
    # The root beta serves absolute badge links from every docs version. A /dev/lite build would break them.
    lite = _load("build_lite")
    assert "/arm-planning-is-not-magic/lite/lab/" in lite.BADGE
    assert "tools/build_lite.py --output-dir site/lite" in steps_run
    assert "--output-dir site/dev/lite" not in steps_run
    assert steps_run.index("tools/versioned_site.py") < steps_run.index("tools/site_budget.py")
    assert steps_run.index("tools/site_budget.py") < steps_run.index("tools/build_lite.py")
    badge = lite.BADGE.format(nb=lite.IN_BROWSER[0])
    for ref in ("master", "v1.3.0"):
        assert "/arm-planning-is-not-magic/lite/lab/" in prep.adapt(
            badge, "01_configuration_space.md", ref=ref, root=ROOT)


def test_end_to_end_versioned_site_build(tmp_path):
    if not any(importlib.util.find_spec(engine) for engine in ("zensical", "mkdocs")):
        pytest.skip("no site engine installed (pip install -e '.[site]')")
    pytest.importorskip("nbconvert")
    out = tmp_path / "site"
    targets = vs.build_site(out, repo=ROOT, min_major=99)  # builds current HEAD as `dev` cleanly
    assert [t["version"] for t in targets] == ["dev"]
    assert (out / "versions.json").is_file()
    assert (out / "index.html").is_file()
    assert (out / "dev" / "index.html").is_file()
    # The development version shows its banner from the first paint, not after versions.json: no layout shift.
    assert '[data-md-component="outdated"][hidden] { display: block; }' in (out / "dev" / "index.html").read_text(
        encoding="utf-8")


def test_assembled_versioned_layout_and_budget_prefix(tmp_path, monkeypatch):
    def fake_build_version(target, *, repo, out_dir, site_url_base, engine, widgets_dir=None):
        out_dir.mkdir(parents=True, exist_ok=True)
        (out_dir / "index.html").write_text(f"<h1>{target['version']}</h1>\n", encoding="utf-8")
        (out_dir / "01_configuration_space").mkdir()
        (out_dir / "01_configuration_space" / "index.html").write_text("<h1>ch01</h1>\n", encoding="utf-8")

    monkeypatch.setattr(vs, "detect_engine", lambda requested="auto": "mkdocs")
    monkeypatch.setattr(vs, "git_tags", lambda repo=ROOT: ["v1.1.1"])
    monkeypatch.setattr(vs, "build_version", fake_build_version)

    out = tmp_path / "site"
    targets = vs.build_site(out, repo=ROOT)
    assert [t["version"] for t in targets] == ["v1", "dev"]
    assert json.loads((out / "versions.json").read_text())[0] == {
        "version": "v1",
        "title": "v1 (1.1.1)",
        "aliases": ["latest"],
    }
    assert 'url=v1/"' in (out / "index.html").read_text(encoding="utf-8")
    assert 'url=../v1/"' in (out / "latest" / "index.html").read_text(encoding="utf-8")
    assert (out / "v1" / "01_configuration_space" / "index.html").is_file()
    assert (out / "dev" / "01_configuration_space" / "index.html").is_file()


def test_every_page_of_the_latest_release_answers_at_latest_and_at_its_old_unversioned_url(tmp_path, monkeypatch):
    """v1.3.1: README, video and bookmarked links like /01_configuration_space/ 404ed once the site was versioned.
    Every page of the latest release now has a redirect at /<page>/ and /latest/<page>/; site_smoke checks it."""
    def fake_build_version(target, *, repo, out_dir, site_url_base, engine, widgets_dir=None):
        for page in ("", "01_configuration_space/", "notebooks/01_configuration_space/"):
            (out_dir / page).mkdir(parents=True, exist_ok=True)
            (out_dir / page / "index.html").write_text(f"<h1>{target['version']} {page}</h1>\n", encoding="utf-8")

    monkeypatch.setattr(vs, "detect_engine", lambda requested="auto": "mkdocs")
    monkeypatch.setattr(vs, "git_tags", lambda repo=ROOT: ["v1.3.0"])
    monkeypatch.setattr(vs, "build_version", fake_build_version)
    out = tmp_path / "site"
    vs.build_site(out, repo=ROOT)
    for stub, target in (("01_configuration_space", "../v1/01_configuration_space/"),
                         ("latest/01_configuration_space", "../../v1/01_configuration_space/"),
                         ("notebooks/01_configuration_space", "../../v1/notebooks/01_configuration_space/"),
                         ("latest/notebooks/01_configuration_space", "../../../v1/notebooks/01_configuration_space/")):
        html = (out / stub / "index.html").read_text(encoding="utf-8")
        assert f'url={target}"' in html and "location.search + location.hash" in html      # query and anchor kept
        assert '<meta name="robots" content="noindex">' in html
        assert f'<link rel="canonical" href="{vs.SITE_URL_BASE.rstrip("/")}/{target.lstrip("./")}">' in html
    assert (out / "v1" / "index.html").read_text(encoding="utf-8").startswith("<h1>v1")     # versions untouched
    assert (out / "dev" / "01_configuration_space" / "index.html").read_text(encoding="utf-8").startswith("<h1>dev")
    monkeypatch.syspath_prepend(str(ROOT / "tools"))
    smoke = _load("site_smoke")
    assert smoke.deep_link_problems(out) == []
    (out / "notebooks" / "01_configuration_space" / "index.html").unlink()                 # a regression
    assert smoke.deep_link_problems(out) == [
        "/notebooks/01_configuration_space/: not a redirect to /v1/notebooks/01_configuration_space/ "
        "(old and /latest/ links must keep working)"]


def test_site_budget_checks_one_version_by_prefix(tmp_path, monkeypatch):
    pytest.importorskip("playwright")          # site_budget drives a browser; [all,test] (Docker) has no Playwright
    out = tmp_path / "site"
    for version in ("v1", "dev"):
        for page in ("", "01_configuration_space/"):
            (out / version / page).mkdir(parents=True, exist_ok=True)
            (out / version / page / "index.html").write_text("<h1>page</h1>\n", encoding="utf-8")
    monkeypatch.syspath_prepend(str(ROOT / "tools"))
    budget = _load("site_budget")
    prefix = "dev/"
    found = [p for p in budget.DEFAULT_PAGES if (out / f"{prefix}{p}" / "index.html").is_file()]
    assert found == ["", "01_configuration_space/"]
    assert budget.check("", {"has_ur5_viewer": False, "widgets": 0, "three_d_files": [], "fallbacks_fetched": [],
                             "scrolled_kb": {"widget_js": 1.0, "own_js": 100.0, "third_party": 15.0, "total": 800.0}}) == []


SMALL_TABLE_LINK = ('<div class="md-typeset"><table><tr><td><a href="#x" style="font-size:8px;line-height:8px">x</a>'
                    '</td></tr></table></div>')   # a 24 px target-size failure, the rule site_smoke took from axe (#92)


def _versioned_site(out, latest="v2"):
    """A tiny versioned site: v1 (archived), v2 (latest) and dev, each one page breaking the table-link rule."""
    for version in ("v1", "v2", "dev"):
        (out / version).mkdir(parents=True)
        (out / version / "index.html").write_text(f"<!DOCTYPE html><html lang='en'><title>{version}</title>"
                                                   f"<body>{SMALL_TABLE_LINK}</body></html>\n", encoding="utf-8")
    targets = [{"version": "v2", "title": "v2", "aliases": ["latest"] if latest == "v2" else []},
               {"version": "v1", "title": "v1", "aliases": []}, {"version": "dev", "title": "dev", "aliases": []}]
    (out / "versions.json").write_text(vs.versions_json(targets), encoding="utf-8")
    (out / "index.html").write_text(vs.redirect_html(f"{latest}/"), encoding="utf-8")
    (out / "latest").mkdir()
    (out / "latest" / "index.html").write_text(vs.redirect_html(f"../{latest}/"), encoding="utf-8")


def test_only_dev_and_latest_are_current_archived_versions_are_frozen(tmp_path, monkeypatch):
    monkeypatch.syspath_prepend(str(ROOT / "tools"))               # site_smoke imports its neighbour static_server
    smoke = _load("site_smoke")
    _versioned_site(tmp_path)
    assert smoke.frozen_versions(tmp_path) == {"v1"}
    assert smoke.frozen_versions(tmp_path / "v1") == set()        # an unversioned site: nothing is frozen


def test_site_smoke_follows_redirects_and_checks_a11y_on_current_versions_only(tmp_path, monkeypatch):
    pytest.importorskip("playwright")
    monkeypatch.syspath_prepend(str(ROOT / "tools"))
    smoke = _load("site_smoke")
    _versioned_site(tmp_path)
    try:
        problems = smoke.check_site(tmp_path, axe=False)
    except Exception as error:                                     # Playwright without its browser installed
        pytest.skip(f"no headless Chromium: {error}")
    failing = sorted({p.split(": ")[0].rstrip("/").rsplit("/", 1)[-1] for p in problems})
    assert failing == ["dev", "v2"], problems                     # v1 is frozen; / and /latest/ redirect fine

    shutil.rmtree(tmp_path / "v2")                                 # a redirect whose target is gone
    problems = smoke.check_site(tmp_path, axe=False)
    assert any("HTTP 404" in p and "/latest/" in p.split(": ")[0] for p in problems), problems


def test_zensical_builds_old_releases_like_the_current_site(tmp_path):
    """A tag from before the Zensical switch has no `variant` and no `custom_dir`: built with Zensical it gets the
    classic variant and the current overrides/ (the outdated banner), so every version looks the same. MkDocs builds
    are left as they were."""
    old = tmp_path / "mkdocs.yml"
    old.write_text("site_name: x\ntheme:\n  name: material\nnav:\n  - Home: index.md\n", encoding="utf-8")
    (tmp_path / "overrides").mkdir()
    (tmp_path / "overrides" / "main.html").write_text("{% extends 'base.html' %}\n", encoding="utf-8")
    out = tmp_path / "mkdocs.versioned.yml"
    vs.prepare_config(old, out, "v1", engine="zensical")
    theme = yaml.safe_load(out.read_text(encoding="utf-8"))["theme"]
    assert theme["variant"] == "classic" and theme["custom_dir"] == "overrides"
    vs.prepare_config(old, out, "v1", engine="mkdocs")
    assert yaml.safe_load(out.read_text(encoding="utf-8"))["theme"] == {"name": "material"}


def test_zensical_prepares_every_release_with_todays_site_prep(tmp_path, monkeypatch):
    """A release's own site_prep wrote raw-HTML URLs for MkDocs; under Zensical they'd be one level too deep."""
    snap = tmp_path / "snap"
    (snap / "tools").mkdir(parents=True)
    (snap / "tools" / "site_prep.py").write_text("# the release's own, with --ref\n", encoding="utf-8")
    calls = []
    monkeypatch.setattr(vs.subprocess, "run", lambda cmd, **kw: calls.append(cmd))
    current = ROOT / "tools" / "site_prep.py"
    assert vs._run_site_prep(snap, "v1.2.0", fallback_prep=current, engine="zensical") is False   # not pre-E1
    assert calls[-1][1] == str(current) and "--root" in calls[-1]
    vs._run_site_prep(snap, "v1.2.0", fallback_prep=current, engine="mkdocs")
    assert calls[-1][1] == str(snap / "tools" / "site_prep.py")


def test_the_axe_gate_flags_a_current_page_and_spares_a_frozen_one(tmp_path, monkeypatch):
    """site_smoke runs axe-core (WCAG 2.2 AA) at 375/1280 px, light and dark, on the pages built from this tree (dev/):
    here an empty table header, the A4 finding axe reported before v1.3, is caught on dev. The release folders, latest
    (v2) included, are built from tags that can't change, so they aren't axed."""
    pytest.importorskip("playwright")
    monkeypatch.syspath_prepend(str(ROOT / "tools"))
    smoke = _load("site_smoke")
    if not smoke.AXE.is_file():
        pytest.skip("axe-core not installed (npm --prefix web ci)")
    _versioned_site(tmp_path)
    for version in ("v1", "v2", "dev"):
        (tmp_path / version / "index.html").write_text(
            "<!DOCTYPE html><html lang='en'><head><title>t</title></head><body><main><h1>t</h1><table><thead><tr>"
            "<th></th><th>value</th></tr></thead><tbody><tr><td>a</td><td>1</td></tr></tbody></table></main></body>"
            "</html>\n", encoding="utf-8")
    try:
        problems = smoke.check_site(tmp_path)
    except Exception as error:                                     # Playwright without its browser installed
        pytest.skip(f"no headless Chromium: {error}")
    axe = [p for p in problems if ": axe empty-table-header:" in p]
    assert {p.split("/")[3] for p in axe} == {"dev"}, problems
    assert len(axe) == len(smoke.AXE_VIEWS) == 5                    # dev's page, in all 5 views (320 px included)


def test_every_release_gets_todays_repository_link_that_fetches_nothing(tmp_path):
    """A release tagged with its own overrides/ (v1.3.0 has main.html) still gets today's partials/source.html, so its
    pages don't fetch star counts from api.github.com either; a pre-switch tag gets the whole folder."""
    repo, tagged, pre_switch = tmp_path / "repo", tmp_path / "v1.3.0", tmp_path / "v1.1.0"
    (repo / "overrides" / "partials").mkdir(parents=True)
    (repo / "overrides" / "main.html").write_text("today's banner\n", encoding="utf-8")
    (repo / "overrides" / "partials" / "source.html").write_text("today's link\n", encoding="utf-8")
    (tagged / "overrides").mkdir(parents=True)
    (tagged / "overrides" / "main.html").write_text("the tag's banner\n", encoding="utf-8")
    pre_switch.mkdir()
    vs._todays_theme(repo, tagged)
    vs._todays_theme(repo, pre_switch)
    assert (tagged / "overrides" / "main.html").read_text() == "the tag's banner\n"          # its own banner kept
    for snap in (tagged, pre_switch):
        assert (snap / "overrides" / "partials" / "source.html").read_text() == "today's link\n"
    assert (pre_switch / "overrides" / "main.html").read_text() == "today's banner\n"


def test_the_repository_link_has_no_data_component_that_fetches_stats():
    link = (ROOT / "overrides" / "partials" / "source.html").read_text(encoding="utf-8")
    assert 'class="md-source"' in link and "{{ config.repo_url }}" in link
    assert "data-md-component" not in link.split("-#}")[-1]


def test_site_smoke_fails_on_any_off_site_request(tmp_path, monkeypatch):
    """Every page must come entirely from this site (docs/privacy.md): an image, script or fetch to another server is
    a problem, named by URL, and it is refused, so a slow third party can't stall the check either."""
    pytest.importorskip("playwright")
    monkeypatch.syspath_prepend(str(ROOT / "tools"))
    smoke = _load("site_smoke")
    (tmp_path / "index.html").write_text(
        "<!DOCTYPE html><html lang='en'><head><title>t</title></head><body><main><h1>t</h1>"
        "<img src='local.svg' alt='a local badge'><img src='https://img.shields.io/badge/a-b-blue' alt='remote'>"
        "<script>fetch('https://api.github.com/repos/x/y').catch(() => {})</script></main></body></html>\n",
        encoding="utf-8")
    (tmp_path / "local.svg").write_text('<svg xmlns="http://www.w3.org/2000/svg" width="1" height="1"/>\n',
                                        encoding="utf-8")
    from playwright.sync_api import Error, sync_playwright
    with sync_playwright() as pw:                                  # skip only for a missing browser, never a hang
        try:
            pw.chromium.launch().close()
        except Error as error:
            pytest.skip(f"no headless Chromium: {error}")
    problems = smoke.check_site(tmp_path, axe=False)
    off_site = sorted(p.split("off-site request: ")[1] for p in problems if "off-site request: " in p)
    assert off_site == ["https://api.github.com/repos/x/y", "https://img.shields.io/badge/a-b-blue"], problems
    assert not [p for p in problems if "local.svg" in p]


def test_site_smoke_fails_a_clone_url_with_a_tag_glued_on(monkeypatch):
    """`git clone https://….git@v1.4.0` is a repository that doesn't exist (#140); pip's `git+https://….git@v1.4.0` is fine."""
    monkeypatch.syspath_prepend(str(ROOT / "tools"))               # site_smoke imports its neighbour static_server
    smoke = _load("site_smoke")
    repo = "https://github.com/autonomics-labs/arm-planning-is-not-magic"
    pip = f'<pre><code><span>%pip install "arm-planning-is-not-magic @ git+{repo}.git@v1.4.2"</span></code></pre>'
    clone = f'<pre><code><span class="n">git</span> clone --branch v1.4.2 <span>{repo}.git</span></code></pre>'
    assert smoke.text_problems(pip + clone) == []
    broken = f'<pre><code><span class="n">git</span> clone <span>{repo}.git@v1.4.0</span>\ncd x</code></pre>'
    assert smoke.text_problems(broken) == [f"text: {repo}.git@ is not a repository URL (git clone --branch <tag> <url> is)"]
    assert smoke.text_problems(f"<script>const u = '{repo}.git@v1';</script>") == []   # not text a reader sees


def test_site_smoke_fails_display_maths_left_as_source(monkeypatch):
    """A `$$` block that isn't its own paragraph is shown as TeX source (#141); code and KaTeX's annotation may hold `$$`."""
    monkeypatch.syspath_prepend(str(ROOT / "tools"))
    smoke = _load("site_smoke")
    raw = "<li><p>As a matrix (<code>_rpy_to_matrix</code>):\n$$\nR(\\text{roll}) = R_z R_y R_x\n$$</p></li>"
    assert smoke.text_problems(raw) == ["text: unrendered display maths: $$ R(\\text{roll}) = R_z R_y R_x $$"]
    assert smoke.text_problems(raw, maths=False) == []             # a release folder's text is its tag's
    rendered = ('<div class="arithmatex" translate="no"><span class="katex"><math><semantics><mi>R</mi>'
                '<annotation encoding="application/x-tex">R $$</annotation></semantics></math></span></div>'
                "<p>Write <code>$$ … $$</code> on lines of their own.</p><pre><code>echo $$</code></pre>")
    assert smoke.text_problems(rendered) == []


def test_site_smoke_fails_mathml_that_states_a_different_formula(monkeypatch):
    """KaTeX writes `s_{\\max}` as an <msub> with three children (#147): what a screen reader gets is not the formula."""
    monkeypatch.syspath_prepend(str(ROOT / "tools"))
    smoke = _load("site_smoke")

    def formula(sub, tex):
        return (f'<span class="katex"><math><semantics><mrow><msub><mi>s</mi>{sub}</msub><mo>≤</mo></mrow>'
                f'<annotation encoding="application/x-tex">{tex}</annotation></semantics></math></span>')

    good = formula('<mtext>max</mtext>', r"s_{\text{max}}") + formula('<mrow><mi>i</mi><mo>+</mo><mn>1</mn></mrow>', "s_{i+1}")
    assert smoke.text_problems(good) == []
    bad = formula('<mi>max</mi><mo>\u2061</mo>', r"s_{\max} \le 1")
    assert smoke.text_problems(good + bad) == [r"maths: <msub> has 3 parts, not 2, in s_{\max} \le 1"]
    assert smoke.text_problems(bad, maths=False) == []
