"""Turn the GitHub-first repo into a plain-Markdown docs tree that any static-site engine can build.

    python tools/site_prep.py                  # writes build/site-src/ (mkdocs.yml's docs_dir)
    python tools/site_prep.py --out DIR

The docs are written to read well on GitHub, so the site adapts them, not the other way round. This step does it
before the engine runs, so the engine needs no hooks and no plugins (Zensical, with plain-Markdown inputs: #66):

1. Pages from outside docs/ are added: README.md becomes the home page (index.md), exercises/README.md the exercises
   page, and each notebook is converted to Markdown (nbconvert), its plots saved as PNGs with their titles as alt text.
2. Relative links are re-pointed. A link to a file that is part of the site becomes a site link
   (`../notebooks/08_x.ipynb` -> the notebook's page). Any other repo file (`../core/...`, `../demos/...`) becomes a
   link to that file on GitHub, so strict builds catch real typos.
3. GitHub-only Markdown is translated: ```math fences and $`...`$ become the $$ and $ maths the site renders,
   `> [!TIP]` alerts become admonitions, `<details>` blocks get `markdown="1"`
   so the Markdown inside them renders, and lists written the GitHub way (2-space nesting, or no blank line before
   the list) are re-indented the way Python-Markdown needs.

HTML-level touches (lazy images, GIF-to-video, integrity checks) run after the build: tools/site_post.py.
"""

import argparse
import html
import json
import posixpath
import re
import shutil
import tempfile
from pathlib import Path
from urllib.parse import quote, unquote

REPO_URL = "https://github.com/autonomics-labs/arm-planning-is-not-magic"
ROOT = Path(__file__).resolve().parents[1]
DEFAULT_OUT = ROOT / "build" / "site-src"

# Repo files that become site pages: repo path -> path inside the site.
EXTRA_PAGES = {"README.md": "index.md", "exercises/README.md": "exercises.md"}
NOTEBOOK_DIR = "notebooks"
WIDGETS = "assets/widgets/widgets.js"
# Notebook pages stay out of search. A notebook repeats its chapter's terms in code and printouts, so its page
# competed with the chapter that teaches the idea, and its code was a third of the index every page downloads.
# Without them (measured on the v1.3 site): index 165 -> 113 kB gzipped; tools/search_eval.py top-1 65 % -> 75 %,
# MRR 0.81 -> 0.87. Each notebook is one click from its chapter. Theme-specific front matter; other engines ignore it.
NOTEBOOK_FRONT_MATTER = "---\nsearch:\n  exclude: true\n---\n\n"

_LINK = re.compile(r"(\]\(|\b(?:href|src|srcset)=\")([^)\"\s]+)")
# Badges: the README and chapters show live ones from img.shields.io, Colab and GitHub, which GitHub renders. On the
# site the same badges are local SVGs made here, so reading a page sends no request to another server (privacy page).
BADGE_DIR = "assets/badges"
# Every way a page can show an off-site image: Markdown (alt text may hold [brackets], a "title" may follow the URL),
# a reference-style image's definition, and an HTML src or srcset in either quote style.
_ALT = r"!\[(?:[^\[\]]|\[[^\]]*\])*\]"
_MD_IMAGE = re.compile(_ALT + r"\(\s*<?(https?://[^\s)>]+)>?(?:\s+(?:\"[^\"]*\"|'[^']*'|\([^)]*\)))?\s*\)")
_MD_IMAGE_REF = re.compile(r"!\[((?:[^\[\]]|\[[^\]]*\])*)\](?:\[([^\]]*)\])?")
_REF_DEFINITION = re.compile(r"^ {0,3}\[([^\]]+)\]:\s*<?(https?://[^\s>]+)>?", re.M)
_HTML_IMAGE = re.compile(r"<(?:img|source)\b[^>]*>", re.I)
# Every src and srcset attribute in such a tag, its value in either quotes or none (data-src and the like aren't).
_HTML_IMAGE_URL = re.compile(r"(?<![\w-])(?:src|srcset)\s*=\s*(?:\"([^\"]*)\"|'([^']*)'|([^\s\"'>]+))", re.I)
_SHIELDS_STATIC = re.compile(r"https://img\.shields\.io/badge/([^?]+)")
_SHIELDS_COLORS = {"brightgreen": "#4c1", "green": "#97ca00", "yellowgreen": "#a4a61d", "yellow": "#dfb317",
                   "orange": "#fe7d37", "red": "#e05d44", "blue": "#007ec6", "lightgrey": "#9f9f9f", "grey": "#555"}
_ZENODO_BADGE = re.compile(r"https://zenodo\.org/badge/DOI/(10\.5281/zenodo\.\d+)\.svg")   # the DOI badge
_RELEASE_BADGE = "https://img.shields.io/github/v/release/autonomics-labs/arm-planning-is-not-magic"
_COLAB_BADGE = "https://colab.research.google.com/assets/colab-badge.svg"
_CI_BADGE = re.compile(re.escape(REPO_URL) + r"/actions/workflows/[\w.-]+/badge\.svg(\?\S*)?")
_ALERT = re.compile(r"^> \[!(NOTE|TIP|IMPORTANT|WARNING|CAUTION)\]\s*$")
_ADMONITION = {"NOTE": "note", "TIP": "tip", "IMPORTANT": "info", "WARNING": "warning", "CAUTION": "danger"}


def _repo_path(page_src: str) -> str:
    """Where a site page lives in the repo (README.md for index.md, docs/X for chapter X, notebooks/X.ipynb)."""
    for repo_path, site_path in EXTRA_PAGES.items():
        if page_src == site_path:
            return repo_path
    if page_src.startswith(f"{NOTEBOOK_DIR}/"):
        return page_src[:-len(".md")] + ".ipynb"
    return f"docs/{page_src}"


def _site_target(repo_target: str):
    """Site path for a repo file that is part of the site, else None."""
    if repo_target in EXTRA_PAGES:
        return EXTRA_PAGES[repo_target]
    if repo_target.startswith("docs/"):
        return repo_target[len("docs/"):]
    if repo_target.startswith(f"{NOTEBOOK_DIR}/") and repo_target.endswith(".ipynb"):
        return repo_target[:-len(".ipynb")] + ".md"
    if re.match(rf"{NOTEBOOK_DIR}/[^/]+_files/", repo_target):
        return repo_target  # a notebook's plots, written next to its page by notebook_to_markdown()
    return None


def _page_url(site_path: str) -> str:
    """The URL a site file ends up at, with directory URLs (`08_toppra.md` -> `08_toppra/`, `index.md` -> ``)."""
    if not site_path.endswith(".md"):
        return site_path
    stem = site_path[:-len(".md")]
    if stem == "index" or stem.endswith("/index"):
        return stem[:-len("index")]
    return stem + "/"


_COLAB_MASTER = re.compile(r"(/autonomics-labs/arm-planning-is-not-magic/(?:blob|tree)/)master(/)")
# Only pip's form takes `@ref` after the URL: `git clone https://….git@v1.4.0` is a repository that doesn't exist (#140).
_PIP_PIN = re.compile(r"(git\+https://github\.com/autonomics-labs/arm-planning-is-not-magic\.git)(?:@[0-9A-Za-z._-]+)?")
_CLONE = re.compile(r"\bgit clone (?:--branch \S+ )?(https://github\.com/autonomics-labs/arm-planning-is-not-magic\.git)")


def _pin_ref(text: str, ref: str) -> str:
    """For a release build (`ref != 'master'`), point GitHub/Colab links, pip installs and clones at that tag."""
    if ref == "master":
        return text
    text = _COLAB_MASTER.sub(rf"\g<1>{ref}\2", text)
    text = _CLONE.sub(rf"git clone --branch {ref} \1", text)
    return _PIP_PIN.sub(rf"\1@{ref}", text)


def _rewrite(text: str, page_src: str, ref: str = "master", root: Path = ROOT) -> str:
    """Re-point every relative link in `text` (a page at site path `page_src`).

    Links become relative `.md` paths (and asset paths) from the page's source file, which Zensical checks and
    resolves to the final URL. That includes raw HTML (`src`, `href`, `srcset`): Zensical rewrites those too, relative
    to the source file, so a URL already made relative to the rendered page would gain one `../` too many (#66).
    """
    page_dir = posixpath.dirname(_repo_path(page_src))

    def fix(match):
        prefix, target = match.groups()
        if re.match(r"^([a-z]+:|#|/)", target):
            return match.group(0)  # absolute URL, anchor or site-absolute path: leave it
        path, _, anchor = target.partition("#")
        repo_target = posixpath.normpath(posixpath.join(page_dir, path))
        site_target = _site_target(repo_target)
        if site_target is None:
            kind = "tree" if (root / repo_target).is_dir() else "blob"
            new = f"{REPO_URL}/{kind}/{ref}/{repo_target}"
        else:
            new = posixpath.relpath(site_target, posixpath.dirname(page_src) or ".")
        return prefix + new + (f"#{anchor}" if anchor else "")

    return _pin_ref(_LINK.sub(fix, text), ref)


def _text_width(text: str) -> float:
    """About how wide `text` is in 11 px Verdana, the badge font (close enough to centre it)."""
    widths = {" ": 3.9, ".": 4.0, ",": 4.0, "|": 4.7, "-": 4.6, "i": 3.1, "l": 3.1, "j": 3.4, "f": 3.9, "t": 4.3,
              "r": 4.7, "I": 4.2, "m": 10.6, "w": 9.0, "M": 9.0, "W": 11.0}
    return sum(widths.get(c, 7.6 if c.isupper() else 7.0 if c.isdigit() else 6.6) for c in text)


def badge_svg(label: str, message: str, color: str) -> str:
    """A flat two-part badge (label | message), like the shields.io ones it replaces, as a standalone SVG."""
    color = _SHIELDS_COLORS.get(color.lower(), color if color.startswith("#") else f"#{color}")
    hexes = color[1:] if len(color) == 7 else "".join(c * 2 for c in color[1:4])
    channels = [int(hexes[i:i + 2], 16) / 255 for i in (0, 2, 4)]
    lum = sum(w * (c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4)
              for w, c in zip((0.2126, 0.7152, 0.0722), channels))
    # The message's text colour: whichever of white and near-black reads better on it (WCAG contrast ratio).
    ink = "#fff" if 1.05 / (lum + 0.05) >= (lum + 0.05) / (0.0137 + 0.05) else "#1b1f23"
    lw, mw = round(_text_width(label)) + 10, round(_text_width(message)) + 10
    name = html.escape(f"{label}: {message}")
    return (f'<svg xmlns="http://www.w3.org/2000/svg" width="{lw + mw}" height="20" role="img" aria-label="{name}">'
            f"<title>{name}</title>"
            f'<rect width="{lw}" height="20" fill="#555"/><rect x="{lw}" width="{mw}" height="20" fill="{color}"/>'
            f'<g font-family="Verdana,DejaVu Sans,sans-serif" font-size="11" text-anchor="middle">'
            f'<text x="{lw / 2}" y="14" fill="#fff">{html.escape(label)}</text>'
            f'<text x="{lw + mw / 2}" y="14" fill="{ink}">{html.escape(message)}</text></g></svg>\n')


def _shields_part(part: str) -> str:
    return unquote(part.replace("__", "\0").replace("_", " ").replace("\0", "_").replace("--", "-"))


def badge_for(url: str, version: str):
    """(file name, label, message, colour) of the local badge for a remote badge image, or None if it isn't one."""
    if url == _COLAB_BADGE:
        return "colab.svg", "Open in", "Colab", "#f9ab00"
    if url == _RELEASE_BADGE:
        return "release.svg", "release", f"v{version}", "blue"
    doi = _ZENODO_BADGE.fullmatch(url)
    if doi:
        return "doi.svg", "DOI", doi.group(1), "blue"
    if _CI_BADGE.fullmatch(url):
        return "ci.svg", "CI", "GitHub Actions", "grey"   # a live status would need GitHub: the link has it
    m = _SHIELDS_STATIC.fullmatch(url.split("?")[0])
    if m:
        parts = re.split(r"(?<!-)-(?!-)", m.group(1))     # label-message-color; "--" is a literal "-"
        if len(parts) == 3:
            label, message, color = (_shields_part(x) for x in parts)
            slug = re.sub(r"[^a-z0-9]+", "-", f"{label}-{message}".lower()).strip("-")
            return f"{slug}.svg", label, message, color
    return None


def localize_badges(markdown: str, page_src: str, version: str, badges: dict) -> str:
    """Point every remote badge image at a local copy (added to `badges`: file name -> SVG); refuse any other
    off-site image, since the site must not make a request to another server."""
    def local(url: str) -> str:
        badge = badge_for(url, version)
        if badge is None:
            raise ValueError(f"{page_src}: off-site image {url}: make it a local file (or a badge in site_prep.py)")
        name, label, message, color = badge
        badges[name] = badge_svg(label, message, color)
        return posixpath.relpath(f"{BADGE_DIR}/{name}", posixpath.dirname(page_src) or ".")

    def swap(match, group):   # the match with its URL (group `group`) replaced by the local copy's path
        start, end = match.span(group)
        return match.group(0)[:start - match.start()] + local(match.group(group)) + match.group(0)[end - match.start():]

    markdown = _MD_IMAGE.sub(lambda m: swap(m, 1), markdown)
    # Reference-style images: only the definitions images use (a reference link to a web page stays a link).
    image_labels = {(m.group(2) or m.group(1)).strip().lower() for m in _MD_IMAGE_REF.finditer(markdown)
                    if not markdown.startswith("(", m.end())}
    markdown = _REF_DEFINITION.sub(lambda m: swap(m, 2) if m.group(1).strip().lower() in image_labels else m.group(0),
                                   markdown)

    def html_image_url(match):
        group = next(g for g in (1, 2, 3) if match.group(g) is not None)
        candidates = [c.strip() for c in match.group(group).split(",")]
        remote = [c.split()[0] for c in candidates if c.split() and re.match(r"https?://", c.split()[0])]
        if not remote:
            return match.group(0)
        if len(candidates) > 1 or len(candidates[0].split()) > 1:   # a srcset ("a.png 1x, ..."): never a badge
            raise ValueError(f"{page_src}: off-site image {remote[0]}: make it a local file")
        return swap(match, group)

    # Every attribute of the tag, not only its first: a local src doesn't excuse an off-site srcset after it.
    return _HTML_IMAGE.sub(lambda tag: _HTML_IMAGE_URL.sub(html_image_url, tag.group(0)), markdown)


def _version(root: Path) -> str:
    m = re.search(r'^version\s*=\s*"([^"]+)"', (root / "pyproject.toml").read_text(encoding="utf-8"), re.M)
    return m.group(1) if m else "dev"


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


_FENCE = re.compile(r"^( *)(`{3,}|~{3,})(.*)$")
_CODE_MATH = re.compile(r"\$`([^`\n]+)`\$")


def _github_math(markdown: str) -> str:
    """The chapters write their maths the two ways GitHub passes to its renderer untouched: display maths in a
    ```math fence and inline maths as $`...`$. In plain $$ ... $$ and $...$, GitHub's Markdown runs first: it eats
    the backslash of \\, \\| \\{ \\\\ (so a matrix loses its rows) and turns _ or * pairs into italics. The GitHub app
    shows both forms as code, raw but intact. Turn them back into the $$ and $ that pymdownx.arithmatex renders."""
    out, fence = [], None
    for line in markdown.split("\n"):
        match = _FENCE.match(line)
        if fence:
            if match and match.group(2).startswith(fence[1]) and not match.group(3).strip():
                line = f"{fence[0]}$$" if fence[2] else line
                fence = None
            out.append(line)
            continue
        if match and not (match.group(2)[0] == "`" and "`" in match.group(3)):  # ``` with a backtick after is code
            fence = (match.group(1), match.group(2), match.group(3).strip() == "math")
            out.append(f"{match.group(1)}$$" if fence[2] else line)
            continue
        out.append(_CODE_MATH.sub(r"$\1$", line))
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


_CHAPTER = re.compile(r"^(\d\d|A\d)_[a-z0-9_]+\.md$")
_FOOTER = "\n---\n\n**Previous:**"


def add_feedback(markdown: str, page_src: str) -> str:
    """A chapter or appendix gets two ways to tell us how it went, just above its Previous/Next footer.

    Questions go to Discussions → Lessons; "this is wrong or unclear" opens the lesson-feedback issue form with the
    chapter filled in. Nothing is sent unless the reader posts it.
    """
    if not _CHAPTER.match(page_src):
        return markdown
    report = f"{REPO_URL}/issues/new?template=lesson.yml&where={quote('docs/' + page_src, safe='')}"
    block = ('\n!!! question "Was this chapter clear?"\n'
             f"    Stuck on something? [Ask in Lessons]({REPO_URL}/discussions/categories/lessons). "
             f"Found something wrong or unclear? [Tell us here]({report}): it's the most useful feedback a course "
             "gets.\n")
    at = markdown.rfind(_FOOTER)
    return markdown[:at] + block + markdown[at:] if at != -1 else markdown.rstrip("\n") + "\n" + block


def adapt(markdown: str, page_src: str, ref: str = "master", root: Path = ROOT) -> str:
    """Everything a GitHub-first Markdown page needs to read the same on the site."""
    markdown = _rewrite(markdown, page_src, ref=ref, root=root)
    markdown = _normalize_lists(_github_math(markdown))
    markdown = _alerts_to_admonitions(markdown)
    markdown = add_feedback(markdown, page_src)
    return re.sub(r"<details>", '<details markdown="1">', markdown)


_TITLE = re.compile(r"""(?:set_title|suptitle|plt\.title)\(\s*[rfbu]*(["'])(.+?)\1""")


def _plot_alt_texts(notebook: dict) -> list:
    """One alt text per image output, in order: the plot's own title(s) from its cell's source (WCAG 1.1.1)."""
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


def notebook_to_markdown(path: Path, out_dir: Path, ref: str = "master") -> str:
    """Convert one notebook (committed with its outputs) to Markdown, writing its plots next to it.

    Returns the Markdown. Plots go to `<stem>_files/` beside the page; each gets its title as alt text.
    """
    import nbformat
    from nbconvert import MarkdownExporter

    notebook = nbformat.read(path, as_version=4)
    resources = {"unique_key": path.stem, "output_files_dir": f"{path.stem}_files"}
    body, resources = MarkdownExporter().from_notebook_node(notebook, resources=resources)
    for name, data in resources.get("outputs", {}).items():
        target = out_dir / name
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(data)
    alts = iter(_plot_alt_texts(json.loads(path.read_text(encoding="utf-8"))))

    def with_alt(_match):
        # Brackets inside the alt text would end the image's [...] early, so they become parentheses.
        alt = next(alts, "Plot produced by the code cell above").replace("[", "(").replace("]", ")")
        return f"![{alt}]("

    body = re.sub(r"!\[png\]\(", with_alt, body)
    # The notebook itself, served next to its plots, so "Download" saves the .ipynb (a same-origin `download` link;
    # GitHub's page for it is HTML, and its raw file opens as text) at the version this site was built from. Stored as
    # .ipynb.json, or the engine would render it as one more page; the link's `download` name saves it as .ipynb.
    download = out_dir / f"{path.stem}_files" / f"{path.name}.json"
    download.parent.mkdir(parents=True, exist_ok=True)
    download.write_bytes(path.read_bytes())
    # A notebook repeats its chapter's terms in code and printouts, so without this its page outranks the chapter
    # that teaches the idea (tools/search_eval.py measures it). Theme-specific front matter; other engines ignore it.
    front_matter = NOTEBOOK_FRONT_MATTER
    return (f"{front_matter}[Download this notebook (.ipynb)]({path.stem}_files/{path.name}.json)"
            f'{{ .md-button download="{path.name}" }}\n\n{body}')


# Videos: the videos site's own list says which chapter has which video. tools/videos.json is a committed copy of it
# (refreshed by tools/refresh_videos.py; CI's weekly run fails when it is out of date), so a build never needs the
# network. `python tools/refresh_videos.py --links` writes each chapter's line into its Markdown, so GitHub shows it
# too, and a test fails if a line is missing or differs from the list. The build applies the same function, which
# changes nothing on such a page (and adds the line to an older release's pages, which don't have it).
VIDEOS = "tools/videos.json"
VIDEOS_SITE = "https://autonomics-labs.github.io/arm-planning-videos/"
WATCH = "[Watch the {clip}](" + VIDEOS_SITE + "#{id}): *{title}*, narrated, with captions."
_WATCH_LINE = re.compile(r"^\[Watch the [^\]\n]*\]\(" + re.escape(VIDEOS_SITE) + r"#[^)]*\)[^\n]*\n\n?", re.M)


def watch_line(video: dict) -> str:
    """The line, naming the clip's length (rounded seconds) only when the list gives one (`duration_s`): never a number
    of our own. The clips are 20 to 45 seconds, and the line says so, so nobody expects a lecture."""
    seconds = video.get("duration_s")
    clip = "clip" if seconds is None else f"{round(seconds)}-second clip"
    return WATCH.format(clip=clip, id=video["id"], title=video["title"])


def video_pages(root: Path = ROOT) -> dict:
    """Site page (e.g. `07_path_vs_trajectory.md`) -> its video, from the copy of the list. Empty for a tree without
    one (releases before 1.4.1, which wrote their links by hand)."""
    listing = root / VIDEOS
    if not listing.is_file():
        return {}
    pages = {}
    for video in json.loads(listing.read_text(encoding="utf-8")):
        chapter = video["chapter"]
        names = (["capstone.md"] if chapter.lower() == "capstone"
                 else sorted(page.name for page in (root / "docs").glob(f"{chapter}_*.md")))
        if len(names) != 1:
            raise ValueError(f"{VIDEOS}: video {video['id']!r} is for chapter {chapter!r}, which names "
                             f"{len(names)} pages in docs/")
        pages[names[0]] = video
    return pages


def link_video(markdown: str, page_src: str, video: dict) -> str:
    """The page with its "Watch the N-second clip" line at the end of its "## At a glance" block, the top of the page: a line
    anywhere else (older pages had it under "## Run it") is removed first."""
    line = watch_line(video)
    markdown = _WATCH_LINE.sub("", markdown, count=1)
    glance = re.search(r"\n## At a glance\n.*?(?=\n---\n|\n## )", markdown, re.S)
    if glance is None:
        raise ValueError(f"{page_src}: no '## At a glance' to put its video link under")
    return f"{markdown[:glance.end()]}\n{line}\n{markdown[glance.end():]}"


def write_video_links(root: Path = ROOT) -> list:
    """Write each chapter's "Watch the clip" line into its Markdown under docs/, from the copy of the list; return
    the pages that changed."""
    changed = []
    for name, video in video_pages(root).items():
        page = root / "docs" / name
        old = page.read_text(encoding="utf-8")
        new = link_video(old, name, video)
        if new != old:
            page.write_text(new, encoding="utf-8")
            changed.append(name)
    return changed


def _prepare(out: Path, ref: str = "master", root: Path = ROOT) -> Path:
    """Write the whole site source tree to `out` (replacing it) and return it."""
    if out.exists():
        shutil.rmtree(out)
    shutil.copytree(root / "docs", out)
    for repo_path, site_path in EXTRA_PAGES.items():
        (out / site_path).write_text((root / repo_path).read_text(encoding="utf-8"), encoding="utf-8")
    for notebook in sorted((root / NOTEBOOK_DIR).glob("*.ipynb")):
        page = out / NOTEBOOK_DIR / f"{notebook.stem}.md"
        page.parent.mkdir(parents=True, exist_ok=True)
        page.write_text(notebook_to_markdown(notebook, page.parent, ref=ref), encoding="utf-8")
    version, badges, videos = _version(root), {}, video_pages(root)
    for page in sorted(out.rglob("*.md")):
        site_path = page.relative_to(out).as_posix()
        if site_path.startswith("assets/"):
            continue  # vendored files (licences, READMEs) are not pages
        text = adapt(page.read_text(encoding="utf-8"), site_path, ref=ref, root=root)
        if site_path in videos:
            text = link_video(text, site_path, videos[site_path])
        page.write_text(localize_badges(text, site_path, version, badges), encoding="utf-8")
    for name, svg in badges.items():
        (out / BADGE_DIR).mkdir(parents=True, exist_ok=True)
        (out / BADGE_DIR / name).write_text(svg, encoding="utf-8")
    widgets = out / WIDGETS
    if not widgets.exists():
        # Local builds without `npm --prefix web run build`: an empty module, so the page loads no 404 and every
        # widget keeps its static fallback figure. The Pages workflow copies web/dist/ into docs/assets/widgets/.
        widgets.parent.mkdir(parents=True, exist_ok=True)
        widgets.write_text("// Widgets not built: pages show their fallback figures. See web/README.md.\nexport {};\n")
    return out


def prepare(out: Path = DEFAULT_OUT, ref: str = "master", root: Path = ROOT) -> Path:
    """Write the site source tree to `out` and return it: staged in full first, then only changed files are replaced,
    so `zensical serve` keeps watching the same directory and rebuilds once."""
    out = out.resolve()
    out.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="site-prep-", dir=out.parent) as temp:
        stage = _prepare(Path(temp) / "src", ref=ref, root=root)
        wanted = set()
        for source in sorted(stage.rglob("*")):
            if not source.is_file():
                continue
            relative = source.relative_to(stage)
            wanted.add(relative)
            target = out / relative
            target.parent.mkdir(parents=True, exist_ok=True)
            if not target.exists() or source.read_bytes() != target.read_bytes():
                source.replace(target)
        for target in out.rglob("*"):
            if target.is_file() and target.relative_to(out) not in wanted:
                target.unlink()
    return out


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--out", type=Path, default=DEFAULT_OUT, help="where to write the tree (default: %(default)s)")
    parser.add_argument("--ref", default="master", help="git ref for external GitHub/Colab links (default: %(default)s)")
    parser.add_argument("--root", type=Path, default=ROOT, help="repository root to read docs from (default: %(default)s)")
    args = parser.parse_args(argv)
    out = prepare(args.out, ref=args.ref, root=args.root.resolve())
    print(f"Site source written to {out} ({sum(1 for _ in out.rglob('*.md'))} Markdown files)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
