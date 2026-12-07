#!/usr/bin/env python3
"""Build the multi-version docs site inside one folder (for GitHub Pages Actions deployment).

    python tools/versioned_site.py --out site
    python tools/versioned_site.py --out site --tag v1.3.0 --dev-ref origin/master
    python tools/versioned_site.py --out site --engine zensical

Policy (docs-platform D1/D2):
  * Keep the newest release tag per major version (`v1`, `v2`, ...) plus `dev` (`master`).
  * The newest kept release carries the `latest` alias; `/` and `/latest/` redirect to it.
  * Write a mike-compatible `versions.json` at the root so Material for MkDocs and Zensical both show the
    version switcher without requiring `mike` or a `gh-pages` branch.
  * Works with either `mkdocs` or `zensical` (`--engine auto|mkdocs|zensical`).
"""

import argparse
import importlib.util
import json
import os
import re
import shutil
import subprocess
import sys
import tarfile
import tempfile
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools import site_prep  # noqa: E402

SITE_URL_BASE = "https://autonomics-labs.github.io/arm-planning-is-not-magic/"
SEMVER_TAG = re.compile(r"^v(\d+)\.(\d+)\.(\d+)$")


def parse_semver(tag: str) -> tuple[int, int, int] | None:
    """Return `(major, minor, patch)` for a stable `vX.Y.Z` tag, else None."""
    match = SEMVER_TAG.fullmatch(tag.strip())
    if not match:
        return None
    return tuple(int(part) for part in match.groups())


def git_tags(repo: Path = ROOT) -> list[str]:
    """Return all git tag names in `repo`."""
    run = subprocess.run(["git", "-C", str(repo), "tag", "-l"], capture_output=True, text=True, check=True)
    return [line.strip() for line in run.stdout.splitlines() if line.strip()]


def select_versions(
    tags: list[str],
    *,
    dev_ref: str = "HEAD",
    tag_ref: str | None = None,
    min_major: int = 1,
    include_dev: bool = True,
) -> list[dict]:
    """Choose the newest `vX.Y.Z` tag per major (>= min_major) plus `dev`.

    The highest kept major carries `aliases: ["latest"]`. If no release tag >= `min_major` exists yet,
    `dev` carries `["latest"]` so the site still has a valid default landing version.
    """
    candidates = list(tags)
    if tag_ref and tag_ref not in candidates:
        candidates.append(tag_ref)

    best_by_major: dict[int, tuple[tuple[int, int, int], str]] = {}
    for tag in candidates:
        ver = parse_semver(tag)
        if ver is None or ver[0] < min_major:
            continue
        prev = best_by_major.get(ver[0])
        if prev is None or ver > prev[0]:
            best_by_major[ver[0]] = (ver, tag)

    ordered = sorted(best_by_major.items(), key=lambda kv: kv[0], reverse=True)
    targets = []
    for index, (major, (ver, tag)) in enumerate(ordered):
        version_str = ".".join(map(str, ver))
        targets.append({
            "version": f"v{major}",
            "title": f"v{major} ({version_str})",
            "ref": tag,
            "link_ref": tag,
            "aliases": ["latest"] if index == 0 else [],
            "is_current": False,
        })

    if include_dev:
        targets.append({
            "version": "dev",
            "title": "dev (master)",
            "ref": dev_ref,
            "link_ref": "master",
            "aliases": [] if ordered else ["latest"],
            "is_current": dev_ref == "HEAD",
        })
    return targets


def default_version(targets: list[dict]) -> str:
    """Return the version folder that carries the `latest` alias (or the first target)."""
    for target in targets:
        if "latest" in target["aliases"]:
            return target["version"]
    return targets[0]["version"]


def versions_json(targets: list[dict]) -> str:
    """Render mike-compatible `versions.json` for Material and Zensical."""
    payload = [{"version": t["version"], "title": t["title"], "aliases": t["aliases"]} for t in targets]
    return json.dumps(payload, indent=2) + "\n"


def redirect_html(target_url: str, canonical: str | None = None) -> str:
    """A redirect page: JavaScript replaces the location keeping the ?query and #anchor; without JavaScript a meta
    refresh goes to the page. noindex keeps it out of search engines; `canonical` (an absolute URL) names the real
    page, so a search engine that indexed the old address moves its result there."""
    link = f'  <link rel="canonical" href="{canonical}">\n' if canonical else ""
    return (
        "<!DOCTYPE html>\n"
        '<html lang="en">\n'
        "<head>\n"
        '  <meta charset="utf-8">\n'
        "  <title>Redirecting</title>\n"
        '  <meta name="robots" content="noindex">\n'
        f"{link}"
        f'  <noscript><meta http-equiv="refresh" content="0; url={target_url}"></noscript>\n'
        f'  <script>window.location.replace({json.dumps(target_url)} + location.search + location.hash);</script>\n'
        "</head>\n"
        f'<body>Redirecting to <a href="{target_url}">{target_url}</a>...</body>\n'
        "</html>\n"
    )


def _rewrite_nav_notebooks(node):
    if isinstance(node, list):
        return [_rewrite_nav_notebooks(item) for item in node]
    if isinstance(node, dict):
        return {k: _rewrite_nav_notebooks(v) for k, v in node.items()}
    if isinstance(node, str) and node.startswith("notebooks/") and node.endswith(".ipynb"):
        return node[:-len(".ipynb")] + ".md"
    return node


def prepare_config(
    cfg_path: Path,
    out_cfg: Path,
    version_id: str,
    *,
    site_url_base: str = SITE_URL_BASE,
    pre_e1: bool = False,
    engine: str = "mkdocs",
) -> None:
    """Write a version-specific `mkdocs.yml` with `site_url` and `extra.version` set.

    With Zensical, a release tagged before the switch (its config names no variant and no `custom_dir`) is built like
    the current site: the classic variant, and the `overrides/` theme folder (the outdated-version banner) when the
    build folder has one. Otherwise an archived version would look different, and show an empty banner."""
    cfg = yaml.safe_load(cfg_path.read_text(encoding="utf-8"))
    cfg["site_url"] = f"{site_url_base.rstrip('/')}/{version_id}/"
    extra = dict(cfg.get("extra") or {})
    extra["version"] = {"provider": "mike", "default": "latest"}
    cfg["extra"] = extra
    if engine == "zensical":
        theme = dict(cfg.get("theme") or {})
        theme.setdefault("variant", "classic")
        if "custom_dir" not in theme and (out_cfg.parent / "overrides" / "main.html").is_file():
            theme["custom_dir"] = "overrides"
        cfg["theme"] = theme
    if pre_e1:
        cfg["docs_dir"] = "build/site-src"
        cfg.pop("hooks", None)
        cfg["plugins"] = ["search"]
        if "nav" in cfg:
            cfg["nav"] = _rewrite_nav_notebooks(cfg["nav"])
    out_cfg.write_text(yaml.safe_dump(cfg, sort_keys=False, allow_unicode=True), encoding="utf-8")


def detect_engine(requested: str = "auto") -> str:
    """Pick `mkdocs` or `zensical` (auto prefers `mkdocs`, then `zensical`)."""
    if requested in ("mkdocs", "zensical"):
        return requested
    if shutil.which("mkdocs") or importlib.util.find_spec("mkdocs") is not None:
        return "mkdocs"
    if shutil.which("zensical") or importlib.util.find_spec("zensical") is not None:
        return "zensical"
    raise SystemExit("Neither mkdocs nor zensical is installed (install `.[site]` or `zensical`).")


def _export_ref(repo: Path, ref: str, dest: Path) -> None:
    dest.mkdir(parents=True, exist_ok=True)
    archive = subprocess.run(
        ["git", "-C", str(repo), "archive", ref],
        capture_output=True,
        check=True,
    )
    with tempfile.NamedTemporaryFile(suffix=".tar") as tmp:
        tmp.write(archive.stdout)
        tmp.flush()
        with tarfile.open(tmp.name) as tf:
            tf.extractall(dest, filter="data")


def _pin_tree_refs(tree: Path, ref: str) -> None:
    if ref == "master":
        return
    for page in sorted(tree.rglob("*.md")):
        if page.relative_to(tree).as_posix().startswith("assets/"):
            continue
        text = page.read_text(encoding="utf-8")
        new = site_prep._pin_ref(text, ref)
        if new != text:
            page.write_text(new, encoding="utf-8")


def _run_site_prep(snapshot: Path, ref: str, *, fallback_prep: Path, engine: str = "mkdocs") -> bool:
    """Run site_prep for `snapshot`; return True if `snapshot` is pre-E1 (no tools/site_prep.py).

    With Zensical, always today's site_prep (on the snapshot's files, via --root): a release's own site_prep was
    written for MkDocs, which left raw HTML alone, so its raw URLs would come out one level too deep under Zensical."""
    own_prep = snapshot / "tools" / "site_prep.py"
    out_src = snapshot / "build" / "site-src"
    if own_prep.exists() and engine != "zensical":
        text = own_prep.read_text(encoding="utf-8")
        cmd = [sys.executable, str(own_prep), "--out", str(out_src)]
        if "--ref" in text:
            cmd += ["--ref", ref]
        subprocess.run(cmd, cwd=snapshot, check=True)
        if "--ref" not in text:
            _pin_tree_refs(out_src, ref)
        return False
    subprocess.run(
        [sys.executable, str(fallback_prep), "--root", str(snapshot), "--out", str(out_src), "--ref", ref],
        cwd=snapshot,
        check=True,
    )
    return not own_prep.exists()


def _run_engine(engine: str, cfg: Path, out_dir: Path, work_dir: Path) -> None:
    env = {**os.environ, "NO_MKDOCS_2_WARNING": "1"}
    if engine == "mkdocs":
        subprocess.run(
            [sys.executable, "-m", "mkdocs", "build", "--strict", "-f", str(cfg), "-d", str(out_dir)],
            cwd=work_dir,
            env=env,
            check=True,
        )
        return
    # Zensical writes to `site/` in the config's directory; run in a clean temp folder when work_dir == repo.
    with tempfile.TemporaryDirectory(prefix="zensical-build-") as ztmp:
        ztmp_path = Path(ztmp)
        z_out = work_dir / "site"
        if z_out.exists():
            backup = ztmp_path / "prev_site"
            shutil.move(str(z_out), str(backup))
        else:
            backup = None
        try:
            subprocess.run([sys.executable, "-m", "zensical", "build", "-f", str(cfg), "--strict", "--clean"],
                           cwd=work_dir, env=env, check=True)   # this interpreter's zensical, like mkdocs above
            if out_dir.exists():
                shutil.rmtree(out_dir)
            out_dir.parent.mkdir(parents=True, exist_ok=True)
            shutil.move(str(z_out), str(out_dir))
        finally:
            if backup is not None and backup.exists():
                shutil.move(str(backup), str(z_out))


def _todays_theme(repo: Path, snap: Path) -> None:
    """Give a release's snapshot today's theme pieces, so every version looks and behaves like the current site: the
    whole overrides/ folder (the outdated-version banner) for a tag from before the Zensical switch, and in every case
    today's repository link, which fetches nothing from api.github.com (a page asks no other server for anything)."""
    if not (snap / "overrides").exists() and (repo / "overrides").is_dir():
        shutil.copytree(repo / "overrides", snap / "overrides")
    source_link = repo / "overrides" / "partials" / "source.html"
    if source_link.is_file() and (snap / "overrides").is_dir():
        (snap / "overrides" / "partials").mkdir(exist_ok=True)
        shutil.copy2(source_link, snap / "overrides" / "partials" / "source.html")


def build_version(
    target: dict,
    *,
    repo: Path,
    out_dir: Path,
    site_url_base: str = SITE_URL_BASE,
    engine: str = "mkdocs",
    widgets_dir: Path | None = None,
) -> None:
    """Build one version (`v1`, `dev`, ...) into `out_dir`."""
    fallback_prep = repo / "tools" / "site_prep.py"
    fallback_post = repo / "tools" / "site_post.py"

    if target["is_current"]:
        pre_e1 = _run_site_prep(repo, target["link_ref"], fallback_prep=fallback_prep, engine=engine)
        with tempfile.NamedTemporaryFile("w", suffix=".yml", dir=repo, delete=False) as tmp_cfg:
            cfg_path = Path(tmp_cfg.name)
        try:
            prepare_config(repo / "mkdocs.yml", cfg_path, target["version"], site_url_base=site_url_base, pre_e1=pre_e1,
                           engine=engine)
            _run_engine(engine, cfg_path, out_dir, repo)
        finally:
            cfg_path.unlink(missing_ok=True)
        subprocess.run([sys.executable, str(fallback_post), str(out_dir)], cwd=repo, check=True)
        return

    with tempfile.TemporaryDirectory(prefix=f"site-{target['version']}-") as tmp:
        snap = Path(tmp)
        _export_ref(repo, target["ref"], snap)
        snap_widgets = snap / "docs" / "assets" / "widgets"
        if widgets_dir and widgets_dir.is_dir() and not (snap_widgets / "widgets.js").exists():
            shutil.copytree(widgets_dir, snap_widgets, dirs_exist_ok=True)
        pre_e1 = _run_site_prep(snap, target["link_ref"], fallback_prep=fallback_prep, engine=engine)
        if engine == "zensical":
            _todays_theme(repo, snap)
        cfg_path = snap / "mkdocs.versioned.yml"
        prepare_config(snap / "mkdocs.yml", cfg_path, target["version"], site_url_base=site_url_base, pre_e1=pre_e1,
                       engine=engine)
        _run_engine(engine, cfg_path, out_dir, snap)
        post = snap / "tools" / "site_post.py"
        subprocess.run([sys.executable, str(post if post.exists() else fallback_post), str(out_dir)], cwd=snap, check=True)


def page_redirects(stage: Path, landing: str, site_url_base: str = SITE_URL_BASE) -> int:
    """Deep links to the latest release, for every one of its pages: /latest/<page>/, the stable form to link to, and
    the unversioned /<page>/ the site served before versioned docs (README links, bookmarks, search results, videos).
    Each is a redirect to /<landing>/<page>/, keeping the #anchor and query. A name the site already uses at its root
    (a version, latest/, versions.json; /lite/ is added later) is never shadowed, and no page is overwritten. Returns
    how many redirects were written."""
    reserved = {entry.name for entry in stage.iterdir()} | {"lite"}
    written = 0
    for page in sorted((stage / landing).rglob("index.html")):
        rel = page.parent.relative_to(stage / landing)
        if rel == Path("."):
            continue                                   # / and /latest/ themselves already redirect
        for folder, depth in ((stage / "latest" / rel, len(rel.parts) + 1), (stage / rel, len(rel.parts))):
            if folder.parent == stage and rel.parts[0] in reserved or (folder / "index.html").exists():
                continue
            folder.mkdir(parents=True, exist_ok=True)
            page = f"{landing}/{rel.as_posix()}/"
            canonical = f"{site_url_base.rstrip('/')}/{page}"
            (folder / "index.html").write_text(redirect_html("../" * depth + page, canonical), encoding="utf-8")
            written += 1
    return written


def root_404(stage: Path, landing: str) -> bool:
    """GitHub Pages answers any missing path (/v9/, /v1/no-such-page/, a mistyped old address) with the ROOT 404.html,
    or with its own bare page when there is none. Copy the latest release's 404 page there: its links and assets are
    absolute (/<repo>/<landing>/...), so it is styled, with the course's navigation home, at any depth."""
    page = stage / landing / "404.html"
    if not page.is_file():
        return False
    shutil.copyfile(page, stage / "404.html")
    return True


def build_site(
    out: Path,
    *,
    repo: Path = ROOT,
    dev_ref: str = "HEAD",
    tag_ref: str | None = None,
    min_major: int = 1,
    include_dev: bool = True,
    site_url_base: str = SITE_URL_BASE,
    engine: str = "auto",
) -> list[dict]:
    """Assemble the complete multi-version site into `out` and return the targets list."""
    chosen_engine = detect_engine(engine)
    targets = select_versions(git_tags(repo), dev_ref=dev_ref, tag_ref=tag_ref, min_major=min_major, include_dev=include_dev)
    widgets_dir = repo / "docs" / "assets" / "widgets"

    with tempfile.TemporaryDirectory(prefix="versioned-site-stage-") as stage_tmp:
        stage = Path(stage_tmp) / "site"
        stage.mkdir()
        for target in targets:
            print(f"Building {target['version']} from {target['ref']} ({chosen_engine})...")
            build_version(
                target,
                repo=repo,
                out_dir=stage / target["version"],
                site_url_base=site_url_base,
                engine=chosen_engine,
                widgets_dir=widgets_dir,
            )
        (stage / "versions.json").write_text(versions_json(targets), encoding="utf-8")
        landing = default_version(targets)
        (stage / "index.html").write_text(redirect_html(f"{landing}/"), encoding="utf-8")
        if landing != "latest":
            latest_dir = stage / "latest"
            latest_dir.mkdir(exist_ok=True)
            (latest_dir / "index.html").write_text(redirect_html(f"../{landing}/"), encoding="utf-8")
            page_redirects(stage, landing, site_url_base)
        root_404(stage, landing)

        if out.exists():
            shutil.rmtree(out)
        shutil.move(str(stage), str(out))
    return targets


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--out", type=Path, default=ROOT / "site", help="output site directory (default: site/)")
    parser.add_argument("--tag", help="release tag being built (e.g. v1.3.0)")
    parser.add_argument("--dev-ref", default="HEAD", help="git ref for `dev` (default: HEAD)")
    parser.add_argument("--no-dev", action="store_true", help="skip building the `dev` version")
    parser.add_argument("--min-major", type=int, default=1, help="ignore tags below this major (default: 1)")
    parser.add_argument("--site-url", default=SITE_URL_BASE, help="base site URL (default: %(default)s)")
    parser.add_argument("--engine", default="auto", choices=("auto", "mkdocs", "zensical"))
    args = parser.parse_args(argv)

    targets = build_site(
        args.out.resolve(),
        repo=ROOT,
        dev_ref=args.dev_ref,
        tag_ref=args.tag,
        min_major=args.min_major,
        include_dev=not args.no_dev,
        site_url_base=args.site_url,
        engine=args.engine,
    )
    print("Versioned site ready:", ", ".join(f"{t['version']} ({t['ref']})" for t in targets))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
