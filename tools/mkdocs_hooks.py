"""MkDocs hooks that turn the GitHub-first repo into the docs site without copying anything.

The docs are written to read well on GitHub, so the site adapts them, not the other way round:

1. Pages from outside docs/ are added at build time: README.md becomes the home page,
   exercises/README.md the exercises page, and notebooks/*.ipynb are rendered by mkdocs-jupyter.
2. Relative links are re-pointed. A link to a file that is part of the site becomes a site link
   (`../notebooks/08_x.ipynb` -> the rendered notebook page). Any other repo file (`../core/...`,
   `../demos/...`) becomes a link to that file on GitHub, so strict builds catch real typos.
3. GitHub-only Markdown is translated: `> [!TIP]` alerts become Material admonitions,
   `<details>` blocks get `markdown="1"` so the Markdown inside them renders, and lists written the GitHub way
   (2-space nesting, or no blank line before the list) are re-indented the way Python-Markdown needs.

Used by mkdocs.yml (`hooks: [tools/mkdocs_hooks.py]`).
"""

import json
import posixpath
import re
import struct
from pathlib import Path

from mkdocs.exceptions import PluginError
from mkdocs.plugins import event_priority
from mkdocs.structure.files import File
from mkdocs.utils import get_relative_url

REPO_URL = "https://github.com/autonomics-labs/arm-planning-is-not-magic"
ROOT = Path(__file__).resolve().parents[1]

# Repo files that become site pages: repo path -> path inside the site.
EXTRA_PAGES = {"README.md": "index.md", "exercises/README.md": "exercises.md"}
NOTEBOOK_DIR = "notebooks"

_LINK = re.compile(r"(\]\(|\b(?:href|src|srcset)=\")([^)\"\s]+)")
_ALERT = re.compile(r"^> \[!(NOTE|TIP|IMPORTANT|WARNING|CAUTION)\]\s*$")
_ADMONITION = {"NOTE": "note", "TIP": "tip", "IMPORTANT": "info", "WARNING": "warning", "CAUTION": "danger"}


WIDGETS = "assets/widgets/widgets.js"

# Every file the site loads from another server, pinned to one exact version, with the Subresource Integrity hash
# of those bytes: if the server ever sent something else, the browser would refuse to run it. Empty today (KaTeX is
# vendored under docs/assets/katex/); the build fails if mkdocs.yml gains a third-party file without a hash here.
#   curl -sL <url> | openssl dgst -sha384 -binary | openssl base64 -A
THIRD_PARTY: dict = {}
_THIRD_PARTY_TAG = re.compile(r'<(?:script|link)\b[^>]*\b(?:src|href)="(https?://[^"]+)"')


def on_config(config):
    """Only load the widgets bundle if it was built (the Pages workflow copies web/dist here).

    Pages keep their static fallback figure otherwise, and local builds don't log a 404. Also refuse to build if a
    third-party script or stylesheet has no integrity hash (THIRD_PARTY).
    """
    if not (Path(config["docs_dir"]) / WIDGETS).exists():
        config["extra_javascript"] = [js for js in config["extra_javascript"] if str(js) != WIDGETS]
    external = [str(f) for f in [*config["extra_javascript"], *config["extra_css"]] if "://" in str(f)]
    unpinned = [url for url in external if url not in THIRD_PARTY]
    if unpinned:
        raise PluginError(f"No integrity hash for {', '.join(unpinned)}: add it to THIRD_PARTY in tools/mkdocs_hooks.py")
    return config


def on_post_page(output, page, config):
    """Add integrity + crossorigin to every pinned third-party <script>/<link>, so the browser checks the bytes."""
    def pin(match):
        tag, url = match.group(0), match.group(1)
        if url not in THIRD_PARTY:
            return tag
        return f'{tag} integrity="{THIRD_PARTY[url]}" crossorigin="anonymous"'
    return _THIRD_PARTY_TAG.sub(pin, output)


@event_priority(100)  # before mkdocs-jupyter, so it sees (and renders) the notebooks
def on_files(files, config):
    """Add the README, the exercises README and the notebooks as site pages."""
    for repo_path, site_path in EXTRA_PAGES.items():
        files.append(File.generated(config, site_path, abs_src_path=str(ROOT / repo_path)))
    for notebook in sorted((ROOT / NOTEBOOK_DIR).glob("*.ipynb")):
        files.append(File.generated(config, f"{NOTEBOOK_DIR}/{notebook.name}", abs_src_path=str(notebook)))
    return files


def _repo_path(page_src: str) -> str:
    """Where a site page lives in the repo (README.md for index.md, docs/X for chapter X)."""
    for repo_path, site_path in EXTRA_PAGES.items():
        if page_src == site_path:
            return repo_path
    return page_src if page_src.startswith(f"{NOTEBOOK_DIR}/") else f"docs/{page_src}"


def _site_target(repo_target: str):
    """Site path for a repo file that is part of the site, else None."""
    if repo_target in EXTRA_PAGES:
        return EXTRA_PAGES[repo_target]
    if repo_target.startswith("docs/"):
        return repo_target[len("docs/"):]
    if repo_target.startswith(f"{NOTEBOOK_DIR}/") and repo_target.endswith(".ipynb"):
        return repo_target
    return None


def _rewrite(text: str, page_src: str, as_url, as_html_url=None) -> str:
    """Re-point every relative link in `text`.

    `as_url(site_path)` formats a Markdown link (MkDocs resolves it further). Raw HTML attributes
    (`src="..."`, `href="..."`) are not touched by MkDocs, so `as_html_url` must return the final
    URL relative to the rendered page; it defaults to `as_url`.
    """
    page_dir = posixpath.dirname(_repo_path(page_src))
    as_html_url = as_html_url or as_url

    def fix(match):
        prefix, target = match.groups()
        to_url = as_url if prefix == "](" else as_html_url
        if re.match(r"^([a-z]+:|#|/)", target):
            return match.group(0)  # absolute URL, anchor or site-absolute path: leave it
        path, _, anchor = target.partition("#")
        repo_target = posixpath.normpath(posixpath.join(page_dir, path))
        site_target = _site_target(repo_target)
        if site_target is not None:
            new = to_url(site_target)
        else:
            kind = "tree" if (ROOT / repo_target).is_dir() else "blob"
            new = f"{REPO_URL}/{kind}/master/{repo_target}"
        return prefix + new + (f"#{anchor}" if anchor else "")

    return _LINK.sub(fix, text)


def _alerts_to_admonitions(markdown: str) -> str:
    out, lines, i = [], markdown.split("\n"), 0
    while i < len(lines):
        match = _ALERT.match(lines[i])
        if not match:
            out.append(lines[i])
            i += 1
            continue
        out.append(f"!!! {_ADMONITION[match.group(1)]} \"\"")
        i += 1
        while i < len(lines) and lines[i].startswith(">"):
            body = lines[i][2:] if lines[i].startswith("> ") else lines[i][1:]
            out.append(("    " + body) if body else "")
            i += 1
    return "\n".join(out)


_LIST_ITEM = re.compile(r"^( *)(?:[-*+]|\d+[.)]) +\S")


def _normalize_lists(markdown: str) -> str:
    """GitHub accepts lists that Python-Markdown misreads, so the site would show them as run-on paragraphs:
    a list right after a paragraph line (no blank line), and nested items indented by 2 spaces (Python-Markdown
    wants 4). Fix both, site-side only. Code fences and quotes ("> ...", turned into admonitions later) are
    left alone, and a list that already nests by 4 is not touched."""
    lines = markdown.split("\n")
    out, block, in_fence = [], [], False

    def flush():
        # One top-level list (its items, nested items, continuation lines and code fences) is complete.
        # If it nests by 2 spaces anywhere, double the indent of every item and text line (2 -> 4, 4 -> 8).
        # A code fence inside an item needs at least 4 spaces: shift it, and everything inside it by the same
        # amount, so the code's own indentation is kept.
        two = any((m := _LIST_ITEM.match(line)) and len(m.group(1)) % 4 == 2 for line in block)
        shift = None  # inside a fence: how far its lines move
        for line in block:
            body = line.lstrip()
            indent = len(line) - len(body)
            if body.startswith(("```", "~~~")):
                if shift is None:  # opening fence
                    target = indent * 2 if two else indent
                    target = max(target, 4) if 0 < target < 4 else target
                    shift = target - indent
                    out.append(" " * target + body)
                else:  # closing fence
                    out.append(" " * (indent + shift) + body)
                    shift = None
            elif shift is not None:
                out.append(" " * (indent + shift) + body if body else line)
            elif body:
                out.append(" " * (indent * 2 if two else indent) + body)
            else:
                out.append(line)
        block.clear()

    in_math = False
    for line in lines:
        stripped = line.lstrip()
        is_fence = stripped.startswith(("```", "~~~"))
        if is_fence and not in_fence and block and not line.startswith(" ") and not block[-1].strip():
            flush()  # a top-level fence after a blank line is not part of the list above it
        if is_fence:
            in_fence = not in_fence
        if line.count("$$") % 2 and not in_fence:
            in_math = not in_math  # $$ ... $$ display math: a "- x" line in it is not a list
            (block if block else out).append(line)
            continue
        if in_fence or is_fence or in_math:
            (block if block else out).append(line)
            continue
        item = _LIST_ITEM.match(line)
        if item and not item.group(1) and not block and re.match(r"\d+[.)]", line) and not re.match(r"1[.)]", line) \
                and out and out[-1].strip():
            item = None  # like GitHub: only an ordered list that starts at 1 can interrupt a paragraph
        if block:
            ends = line.strip() and not line.startswith(" ") and not item and (block[-1] or "").strip() == ""
            if not ends:
                block.append(line)
                continue
            flush()
        if item and not item.group(1):
            if out and out[-1].strip() and not out[-1].lstrip().startswith((">", "|", "<", "#")):
                out.append("")  # a list needs a blank line before it
            block.append(line)
            continue
        out.append(line)
    flush()
    return "\n".join(out)


def _page_relative_url(files, page):
    """Final URL of a site file, relative to the rendered page (for raw HTML)."""
    def as_url(site_path):
        target = files.get_file_from_path(site_path)
        return get_relative_url(target.url, page.url) if target else site_path
    return as_url


def on_page_markdown(markdown, page, config, files):
    page_src = page.file.src_uri
    markdown = _rewrite(markdown, page_src,
                        as_url=lambda site_path: posixpath.relpath(site_path, posixpath.dirname(page_src) or "."),
                        as_html_url=_page_relative_url(files, page))
    markdown = _normalize_lists(markdown)
    markdown = _alerts_to_admonitions(markdown)
    return re.sub(r"<details>", '<details markdown="1">', markdown)


_NO_ALT = 'alt="No description has been provided for this image"'
_TITLE = re.compile(r"""(?:set_title|suptitle|plt\.title)\(\s*[rfbu]*(["'])(.+?)\1""")


def _plot_alt_texts(notebook_path: str) -> list:
    """One alt text per image output, in order: the plot's own title(s) from its cell's source."""
    notebook = json.loads(Path(notebook_path).read_text(encoding="utf-8"))
    alts = []
    for cell in notebook.get("cells", []):
        if cell.get("cell_type") != "code":
            continue
        source = "".join(cell.get("source", []))
        titles = [re.sub(r"\{[^}]*\}", "…", t).strip() for _, t in _TITLE.findall(source)]
        named = "; ".join(t for t in titles[:3] if t)
        text = f"Plot: {named}" if named else "Plot produced by the code cell above"
        for output in cell.get("outputs", []):
            if "image/png" in output.get("data", {}):
                alts.append(text)
    return alts


WIDGET_TAGS = "cspace-twin|planner-stepper|edge-tunnel|path-smoothing|toppra-phase-plane|ur5-viewer"
_WIDGET_IMG = re.compile(rf"(<(?:{WIDGET_TAGS})\b[^>]*>\s*)<img(?![^>]*\bloading=)")
_IMG = re.compile(r"<img(?![^>]*\bloading=)")


def _lazy_images(html):
    """Images load when the reader scrolls near them, except the page's first one (often what paints first).
    A widget's fallback figure is always lazy: once the widget is live the figure is hidden, so it is never fetched."""
    html = _WIDGET_IMG.sub(r'\1<img loading="lazy"', html)
    first = _IMG.search(html)
    if first is None:
        return html
    return html[: first.end()] + _IMG.sub('<img loading="lazy"', html[first.end():])


_GIF_PICTURE = re.compile(r'(?:<a href="[^"]*">)?<picture>.*?<img[^>]*\bsrc="([^"]+)\.gif"[^>]*>.*?</picture>(?:</a>)?',
                          re.DOTALL)
_ATTRIBUTE = re.compile(r'\b(alt|width)="([^"]*)"')


def _gifs_to_videos(html, page, config):
    """On the site, an animated GIF with a same-name .mp4 beside it plays as that video (the README keeps the GIF
    for GitHub). The hero: 760 kB of GIF becomes a 118 kB MP4 behind a small poster that paints at once, with a
    fixed size so nothing below it moves. hero.js plays it unless the reader asked for less motion.
        ffmpeg -i docs/assets/hero.gif -vf "pad=800:534:0:0:white" -movflags +faststart -pix_fmt yuv420p \\
               -c:v libx264 -crf 23 -preset veryslow -an docs/assets/hero.mp4
    """
    def video(match):
        stem = match.group(1)
        files = Path(config["docs_dir"]) / posixpath.normpath(posixpath.join(page.url, stem))
        if not files.with_suffix(".mp4").exists():
            return match.group(0)
        gif_width, gif_height = struct.unpack("<HH", files.with_suffix(".gif").read_bytes()[6:10])
        attrs = dict(_ATTRIBUTE.findall(re.search(r"<img[^>]*>", match.group(0)).group(0)))
        width = int(attrs.get("width", gif_width))
        poster = re.search(r'srcset="([^"]+)"', match.group(0))
        return (f'<video class="gif-video" muted loop playsinline preload="none" width="{width}" '
                f'height="{round(width * gif_height / gif_width)}" aria-label="{attrs.get("alt", "")}"'
                + (f' poster="{poster.group(1)}"' if poster else "")
                + f'><source src="{stem}.mp4" type="video/mp4"></video>')
    return _GIF_PICTURE.sub(video, html)


def on_page_content(html, page, config, files):
    """Make images lazy on every page, and GIFs with an MP4 twin into videos. Notebooks are already HTML when they
    reach us: fix their links and plot alt texts here too."""
    html = _gifs_to_videos(_lazy_images(html), page, config)
    if not page.file.src_uri.endswith(".ipynb"):
        return html

    # mkdocs-jupyter gives every plot the same placeholder alt text (WCAG 1.1.1); use the plot titles instead.
    alts = iter(_plot_alt_texts(page.file.abs_src_path))
    html = re.sub(re.escape(_NO_ALT),
                  lambda _: 'alt="{}"'.format(next(alts, "Plot produced by the code cell above").replace('"', "&quot;")),
                  html)

    return _rewrite(html, page.file.src_uri, _page_relative_url(files, page))
