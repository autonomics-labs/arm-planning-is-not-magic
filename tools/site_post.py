"""Finish the built docs site's HTML (runs after the engine, on its output folder).

    python tools/site_post.py site

1. Images load when the reader scrolls near them, except a page's first one (often what paints first). A widget's
   fallback figure is always lazy: once the widget is live, the figure is hidden, so it is never fetched.
2. An animated GIF with a same-name .mp4 beside it plays as that video (the README keeps the GIF for GitHub).
3. Every third-party <script>/<link> must be pinned with a Subresource Integrity hash (THIRD_PARTY); the step fails
   on one that isn't, and adds integrity + crossorigin to the rest.
4. Markup that carries nothing for a screen reader is hidden from it (axe-core, engine-independent):
   - a task list's disabled checkboxes (the README's "What you'll learn"), which axe reports as unlabelled form fields;
   - the code blocks' empty line-number anchors (`anchor_linenums`), which keep working as link targets but are not
     announced or tab stops. Material's CSS happens to hide them; Zensical's doesn't (axe "link-name", ~88 a page);
   - each heading's "¶" permalink, which ended every heading's name in a screen reader's headings list.
   Formulas in headings and links get a name, and landmark labels lose the TeX delimiters the engine copies into them.
5. "Edit this page" opens the file the page is made from. The engine points every page at docs/<page>.md, but
   site_prep writes the home page, the exercises page and the notebook pages from README.md, exercises/README.md and
   notebooks/*.ipynb (site_prep._repo_path), so their button is re-pointed there. A notebook page loses it: GitHub's
   editor shows a notebook as raw JSON, and the page has its own "Download this notebook" button.
6. Pages without maths omit KaTeX's scripts and stylesheet. Instant navigation keeps them on every page, since
   it can replace the article without reloading the page's scripts.
7. Local PNG figures reserve their space before downloading, including lazy notebook plots and gallery images.
8. The maths is rendered here (tools/prerender_math.mjs, with Node and the same KaTeX), not in the reader's browser,
   where it reflowed the text seconds after a phone loaded a maths-heavy chapter (layout shift 0.8 on chapter 02).
   Then no page needs KaTeX's JavaScript, only its stylesheet. Without Node, the browser renders the maths as before.

Used after `zensical build --strict`; the live `zensical serve` preview omits this finishing step.

Engine-independent on purpose (see tools/site_prep.py): it only reads and writes the built .html files.
"""

import html as html_lib
import json
import posixpath
import re
import shutil
import struct
import subprocess
import sys
from html.parser import HTMLParser
from pathlib import Path
from urllib.parse import unquote, urlsplit

# Every file the site loads from another server, pinned to one exact version, with the Subresource Integrity hash
# of those bytes: if the server ever sent something else, the browser would refuse to run it. Empty today (KaTeX is
# vendored under docs/assets/katex/).
#   curl -sL <url> | openssl dgst -sha384 -binary | openssl base64 -A
THIRD_PARTY: dict = {}
_THIRD_PARTY_TAG = re.compile(r'<(?:script|link)\b[^>]*\b(?:src|href)="(https?://[^"]+)"[^>]*>')
_STYLESHEET_OR_SCRIPT = re.compile(r'^<script\b|rel="(?:stylesheet|modulepreload|preload)"')

WIDGET_TAGS = "|".join(json.loads((Path(__file__).resolve().parents[1] / "web" / "src" / "widgets.json").read_text(encoding="utf-8")))   # the one list of widgets
_WIDGET_IMG = re.compile(rf"(<(?:{WIDGET_TAGS})\b[^>]*>\s*)<img(?![^>]*\bloading=)")
_IMG = re.compile(r"<img(?![^>]*\bloading=)")
_ARTICLE = re.compile(r"<article\b.*?</article>", re.DOTALL)


def image_dimensions(html: str, page_dir: Path) -> str:
    """Reserve a local PNG's aspect ratio, respecting any size the author already chose."""
    def size(match):
        tag = match.group(0)
        attrs = dict(re.findall(r'\b(src|width|height)="([^"]*)"', tag))
        if "width" in attrs and "height" in attrs:
            return tag
        url = urlsplit(attrs.get("src", ""))
        if url.scheme or url.netloc or not url.path.lower().endswith(".png") or url.path.startswith("/"):
            return tag
        try:
            with (page_dir / unquote(url.path)).open("rb") as image:
                header = image.read(24)
            if len(header) != 24 or header[:8] != b"\x89PNG\r\n\x1a\n":
                return tag
            width, height = struct.unpack(">II", header[16:24])
            if not width or not height:
                return tag
            if "width" in attrs:
                extra = f' height="{round(int(attrs["width"]) * height / width)}"'
            elif "height" in attrs:
                extra = f' width="{round(int(attrs["height"]) * width / height)}"'
            else:
                extra = f' width="{width}" height="{height}"'
        except (OSError, ValueError):
            return tag
        return tag[:4] + extra + tag[4:]
    return re.sub(r"<img\b[^>]*>", size, html)


_MATH_ASSETS = {
    "assets/javascripts/katex.js", "assets/katex/katex.min.js",
    "assets/katex/contrib/auto-render.min.js", "assets/katex/katex.min.css",
}


class _ScriptAndLinkTags(HTMLParser):
    """Where each <script>...</script> element and <link> tag is in a page, as [start, end) offsets with its
    attributes, found by an HTML parser: tags in any case, attributes in either quotes or none, whitespace or
    attributes in an end tag, and nothing inside a comment or a script's own text. A regular expression gets some of
    those wrong (CodeQL py/bad-tag-filter); the page itself is only cut at these offsets, never re-serialised."""

    def __init__(self, html: str):
        super().__init__(convert_charrefs=False)
        self.html = html
        self.line_starts = [0] + [i + 1 for i, char in enumerate(html) if char == "\n"]
        self.spans: list = []
        self.script = None
        self.feed(html)
        self.close()

    def _offset(self) -> int:
        line, column = self.getpos()
        return self.line_starts[line - 1] + column

    def handle_starttag(self, tag, attrs):
        start = self._offset()
        end = start + len(self.get_starttag_text())
        if tag == "link":
            self.spans.append((start, end, dict(attrs)))
        elif tag == "script":
            self.script = (start, dict(attrs))

    def handle_startendtag(self, tag, attrs):
        if tag in ("link", "script"):
            start = self._offset()
            self.spans.append((start, start + len(self.get_starttag_text()), dict(attrs)))

    def handle_endtag(self, tag):
        if tag == "script" and self.script is not None:
            start, attrs = self.script
            self.spans.append((start, self.html.index(">", self._offset()) + 1, attrs))
            self.script = None


def math_assets(html: str, prerendered: bool = False) -> str:
    """Avoid downloading and parsing the maths renderer on a page that has no maths, and its JavaScript on every page
    when the maths was rendered at build time (step 8)."""
    keep_css = "arithmatex" in html or "navigation.instant" in html
    keep_js = keep_css and not prerendered
    if keep_css and keep_js:
        return html

    for start, end, attrs in sorted(_ScriptAndLinkTags(html).spans, reverse=True):   # from the end: offsets stay valid
        url = urlsplit(attrs.get("src") or attrs.get("href") or "")
        if not url.scheme and not url.netloc and any(url.path.endswith(path) for path in _MATH_ASSETS):
            if not (keep_css if url.path.endswith(".css") else keep_js):
                html = html[:start] + html[end:]
    return html


def lazy_images(html: str) -> str:
    """Every image after the page's first one (and every widget fallback) gets loading="lazy"."""
    html = _WIDGET_IMG.sub(r'\1<img loading="lazy"', html)
    first = _IMG.search(html)
    if first is None:
        return html
    return html[: first.end()] + _IMG.sub('<img loading="lazy"', html[first.end():])


_GIF_PICTURE = re.compile(r'(?:<a href="[^"]*">)?<picture>.*?<img[^>]*\bsrc="([^"]+)\.gif"[^>]*>.*?</picture>(?:</a>)?',
                          re.DOTALL)
_ATTRIBUTE = re.compile(r'\b(alt|width)="([^"]*)"')


def gifs_to_videos(html: str, page_dir: Path) -> str:
    """A GIF with an .mp4 twin becomes that video (smaller than the GIF, behind a poster that paints at once,
    with a fixed size so nothing below it moves). hero.js plays it unless reduced motion is asked for;
    tools/capture_readme_media.py writes both hero.gif and hero.mp4.
    """
    def video(match):
        stem = match.group(1)
        files = page_dir / posixpath.normpath(stem)
        if not files.with_suffix(".mp4").exists() or not files.with_suffix(".gif").exists():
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


def pin_third_party(html: str, page: str) -> str:
    """integrity + crossorigin on pinned third-party scripts/stylesheets; an unpinned one is an error."""
    def pin(match):
        tag, url = match.group(0), match.group(1)
        if not _STYLESHEET_OR_SCRIPT.search(tag):
            return tag  # a plain <link> (canonical, alternate, icon) loads nothing that runs
        if url not in THIRD_PARTY:
            raise SystemExit(f"{page}: no integrity hash for {url}: add it to THIRD_PARTY in tools/site_post.py")
        return re.sub(r"\s*/?>$", lambda m: f' integrity="{THIRD_PARTY[url]}" crossorigin="anonymous"{m.group(0).lstrip()}', tag)
    return _THIRD_PARTY_TAG.sub(pin, html)


_TASK_BOX = re.compile(r'<input type="checkbox" disabled( checked)?\s*/?>')
_LINE_ANCHOR = re.compile(r'<a id="(__codelineno-[\w-]+)" name="\1" href="#\1"></a>')
_HEADERLINK = re.compile(r'<a class="headerlink" href="([^"]*)" title="Permanent link">')
_NAMED_BY_CONTENT = re.compile(r"(<(h[1-6]|a)\b[^>]*>)(.*?)(</\2>)", re.DOTALL)   # headings and links
_MATH = re.compile(r"<math\b(?![^>]*\baria-label=)([^>]*)>(.*?)</math>", re.DOTALL)
_ANNOTATION = re.compile(r"<annotation\b.*?</annotation>", re.DOTALL)
_TEX_IN_LABEL = re.compile(r'aria-label="([^"]*\\[()\[\]][^"]*)"')


def _math_named(element: re.Match) -> str:
    """A heading's or a link's name is read from its content, and a <math> element adds nothing to it: chapter 02's
    "2. Homogeneous Transforms (SE(3))" reached the headings list, and "On this page", as "( )". Name each formula
    there by its own text."""
    def name(math: re.Match) -> str:
        text = html_lib.unescape(re.sub(r"<[^>]+>", "", _ANNOTATION.sub("", math.group(2))))
        return f'<math{math.group(1)} aria-label="{html_lib.escape(" ".join(text.split()))}">{math.group(2)}</math>'
    return element.group(1) + _MATH.sub(name, element.group(3)) + element.group(4)


def quiet_decorations(html: str) -> str:
    """Step 4, for screen readers (#160):
    - hide the task-list boxes and the code line anchors;
    - hide each heading's "¶" permalink and take it out of the Tab order: inside the heading it ended every heading's
      name ("At a glance ¶") and was a Tab stop per heading. Mouse users keep it; "On this page" links the same
      anchors;
    - name the formulas inside headings and links (only once the maths is rendered here, step 8);
    - drop the TeX delimiters, \\( \\) \\[ \\], that the engine copies into the table of contents' landmark labels."""
    html = _TASK_BOX.sub(lambda m: f'<input type="checkbox" disabled{m.group(1) or ""} aria-hidden="true">', html)
    html = _LINE_ANCHOR.sub(r'<a id="\1" name="\1" href="#\1" aria-hidden="true" tabindex="-1"></a>', html)
    html = _HEADERLINK.sub(r'<a class="headerlink" href="\1" title="Permanent link" aria-hidden="true" tabindex="-1">', html)
    html = _NAMED_BY_CONTENT.sub(_math_named, html)
    return _TEX_IN_LABEL.sub(lambda m: 'aria-label="' + re.sub(r"\\[()\[\]]", "", m.group(1)) + '"', html)


sys.path.insert(0, str(Path(__file__).resolve().parent))
from site_prep import _repo_path  # noqa: E402  (one place knows which repo file each site page comes from)

_EDIT_LINK = re.compile(r'<a href="([^"]*/edit/[^/"]+/)docs/([^"]+\.md)"([^>]*\brel="edit"[^>]*>.*?</a>)', re.DOTALL)


def edit_links(html: str) -> str:
    """Point "Edit this page" at the page's real source, or drop it for a notebook (step 5)."""
    def repoint(match):
        prefix, page_src, rest = match.groups()
        repo_path = _repo_path(page_src)
        if repo_path.endswith(".ipynb"):
            return ""
        return f'<a href="{prefix}{repo_path}"{rest}'
    return _EDIT_LINK.sub(repoint, html)


def prerender_math(site: Path) -> bool:
    """Step 8: render every page's maths with Node. True when done, so KaTeX's JavaScript can go; False without Node
    (the browser renders it). A formula KaTeX can't render fails the build, as --strict does for a broken link."""
    node = shutil.which("node")
    if node is None:
        print("site_post: no Node, so the maths is left for the browser to render (tools/prerender_math.mjs)")
        return False
    run = subprocess.run([node, str(Path(__file__).with_name("prerender_math.mjs")), str(site)],
                         capture_output=True, text=True)
    print(run.stdout.strip())
    if run.returncode != 0:
        raise SystemExit(f"site_post: maths that KaTeX can't render:\n{run.stderr.strip()}")
    if "prerender_math: " not in run.stdout:
        # It always reports what it rendered. Silence means it didn't run, and dropping KaTeX's JavaScript then would
        # leave every formula as raw TeX: fail instead.
        raise SystemExit("site_post: tools/prerender_math.mjs exited without rendering anything or saying why")
    return True


def finish(site: Path) -> int:
    """Apply every step to every page under `site`; return how many pages changed."""
    prerendered = prerender_math(site)
    changed = 0
    for page in sorted(site.rglob("*.html")):
        html = page.read_text(encoding="utf-8")
        new = _ARTICLE.sub(lambda m: image_dimensions(gifs_to_videos(lazy_images(m.group(0)), page.parent), page.parent), html)
        new = math_assets(new, prerendered)
        new = pin_third_party(new, page.relative_to(site).as_posix())
        new = quiet_decorations(new)
        new = edit_links(new)
        if new != html:
            page.write_text(new, encoding="utf-8")
            changed += 1
    return changed


def main(argv=None) -> int:
    argv = sys.argv[1:] if argv is None else argv
    if len(argv) != 1 or not Path(argv[0]).is_dir():
        print(__doc__)
        return 2
    print(f"site_post: finished {finish(Path(argv[0]))} page(s)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
