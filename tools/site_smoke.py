"""Headless smoke test for the built docs site: every page loads cleanly, every widget comes alive.

    python tools/site_prep.py && zensical build --strict && python tools/site_post.py site
    python tools/site_smoke.py site            # needs: pip install playwright && python -m playwright install chromium

For every HTML page in the site it opens the page in headless Chromium (served over HTTP from a
temporary local server, so relative URLs behave as on GitHub Pages) and fails if:
  * the browser logs a console error or an uncaught exception, or any request (script, image,
    stylesheet) fails, e.g. a 404 for the widgets bundle or a figure;
  * a widget element on the page (<cspace-twin>, <planner-stepper>, <toppra-phase-plane>) is not
    upgraded, has no shadow root, or draws nothing (every canvas blank or zero-sized);
  * axe-core finds any WCAG 2.0/2.1/2.2 A or AA (or best-practice) violation, on every page at 320, 375 and 1280 px, in
    light and in dark: the whole site must be axe-clean. axe-core is pinned in web/package.json (npm --prefix web ci);
    widgets are scrolled into view first, so their shadow DOM is checked too. On a versioned site axe runs on dev/,
    the pages built from this tree: a release folder is built from its tag, which can't change, and every release from
    v1.3 on passed this gate as dev;
  * the course's own stricter rules, which axe's spacing allowance would let pass:
    - a link standing in a table cell is less than 24 px tall, or overlaps another link in its cell (#92);
    - a widget's slider is less than 24 px tall (#93);
    - two navigation landmarks share a name, e.g. Material's unnamed code-block <nav>s (#92);
  * a page's text has a command that can't run: a `….git@ref` URL anywhere but in pip's `git+https://…` form, which
    `git clone` reads as a repository that doesn't exist (#140);
  * a page's prose (outside code and the maths' own TeX source) shows a raw `$$`: a display formula that wasn't
    rendered because it doesn't stand as its own paragraph (#141);
  * a formula's MathML, which screen readers read, has a script or fraction with the wrong number of parts, e.g.
    a `max` subscript written as KaTeX's operator: a name and a function sign, three children in an <msub> that
    takes two (#147).

On a versioned site (tools/versioned_site.py: versions.json at the root):
  * the redirect stubs (/ and /latest/) are checked as redirects: each must land on a page that loads;
  * the accessibility rules run on dev/ and on the version marked "latest" only. Older release folders are frozen
    (built from their tag and never edited again), so a rule added later could never pass there. They still get every
    other check: the page loads, no errors, no broken requests, and the widgets come alive.

Exit code 0 means the site is healthy; the report lists each problem with its page.
"""

import argparse
import json
import re
import sys
from html.parser import HTMLParser
from pathlib import Path

from static_server import serve

REDIRECT = "<title>Redirecting</title>"   # tools/versioned_site.py's redirect stubs

AXE = Path(__file__).resolve().parents[1] / "web" / "node_modules" / "axe-core" / "axe.min.js"
AXE_TAGS = ["wcag2a", "wcag2aa", "wcag21a", "wcag21aa", "wcag22aa", "best-practice"]
# 320 px is WCAG 1.4.10's reflow width (1280 px at 400 % zoom): a box that only scrolls sideways there must be
# reachable by keyboard, which 375 px didn't show (chapter 09's timing table).
AXE_VIEWS = [(320, "light", "default"), (375, "light", "default"), (375, "dark", "slate"), (1280, "light", "default"),
             (1280, "dark", "slate")]
# Runs inside the page: wake every widget (they load near the screen), then axe the whole document, shadow DOM included.
RUN_AXE = """
async ([tags, widgets]) => {
  for (const el of document.querySelectorAll(widgets.join(","))) {
    el.scrollIntoView();
    for (let t = 0; t < 60 && !el.shadowRoot?.querySelector("input, canvas, button"); t++) await new Promise((r) => setTimeout(r, 50));
  }
  window.scrollTo(0, 0);
  // Scrolling moves the table of contents' highlight, which fades: let every running transition finish (at most 2 s),
  // or axe measures a colour halfway through it.
  await new Promise((r) => requestAnimationFrame(() => requestAnimationFrame(r)));
  await Promise.race([Promise.all(document.getAnimations().map((a) => a.finished.catch(() => {}))),
                      new Promise((r) => setTimeout(r, 2000))]);
  const result = await axe.run(document, { runOnly: { type: "tag", values: tags } });
  return result.violations.flatMap((v) => v.nodes.map((n) => `${v.id}: ${n.target.join(" > ")}`.slice(0, 160)));
}
"""

# Every widget is checked wherever it appears; --expect-widgets also requires the #45 MVP set on some page.
WIDGETS = list(json.loads((Path(__file__).resolve().parents[1] / "web" / "src" / "widgets.json").read_text(encoding="utf-8")))   # the one list of widgets
REQUIRED = ["cspace-twin", "planner-stepper", "toppra-phase-plane", "trajectory-scrubber"]

# Runs inside the page: is the widget upgraded, and does at least one of its canvases have ink on it?
CHECK_WIDGET = """
async (tag) => {
  const results = [];
  for (const el of document.querySelectorAll(tag)) {
    // A widget loads its code only when it comes near the screen (web/src/loader.ts), so go and look at it.
    el.scrollIntoView();
    for (let t = 0; t < 100 && !el.shadowRoot?.querySelector("canvas"); t++) await new Promise((r) => setTimeout(r, 50));
    await new Promise((r) => requestAnimationFrame(() => requestAnimationFrame(r)));
    const root = el.shadowRoot;
    const canvases = root ? [...root.querySelectorAll("canvas")] : [];
    const drawn = canvases.some((c) => {
      if (!c.width || !c.height) return false;
      const ctx = c.getContext("2d");
      if (!ctx) return true;  // a WebGL canvas (3D viewer): sized and live is the best cheap check
      const pixels = ctx.getImageData(0, 0, c.width, c.height).data;
      for (let i = 3; i < pixels.length; i += 4) if (pixels[i] !== 0) return true;
      return false;
    });
    // WCAG 2.5.8 (#93): every slider at least 24 px tall.
    const sliders = root ? [...root.querySelectorAll('input[type="range"]')].map((s) => s.getBoundingClientRect().height) : [];
    // WCAG 4.1.2: a slider's value is spoken with words (its unit), not as a bare number like "-0.5516".
    const unspoken = root ? [...root.querySelectorAll('input[type="range"]')]
      .filter((s) => !/[A-Za-z]/.test(s.getAttribute("aria-valuetext") || "")).map((s) => s.id || s.getAttribute("aria-label")) : [];
    results.push({ defined: !!customElements.get(tag), shadow: !!root, canvases: canvases.length, drawn,
                   shortSliders: sliders.filter((h) => h < 24).map((h) => Math.round(h * 10) / 10), unspoken });
  }
  return results;
}
"""


# Runs inside the page: the two page-level regressions behind #92 (axe-core's target-size and landmark-unique rules).
CHECK_PAGE_A11Y = """
() => {
  const problems = [];
  // Links that stand in a table cell (not the home page's figure grid, whose links sit inside caption sentences).
  for (const td of document.querySelectorAll(".md-typeset td")) {
    if (td.querySelector(":scope > a > img[width]")) continue;
    const boxes = [...td.querySelectorAll(":scope > a")].flatMap((a) => [...a.getClientRects()].map((r) => [a, r]));
    for (const [a, r] of boxes) {
      if (r.width > 0 && r.height < 24) problems.push(`table link "${a.textContent.trim()}" is ${r.height.toFixed(1)} px tall (< 24)`);
    }
    for (let i = 0; i < boxes.length; i++) for (let j = i + 1; j < boxes.length; j++) {
      const [a, p] = boxes[i], [b, q] = boxes[j];
      if (a !== b && p.left < q.right - 0.5 && q.left < p.right - 0.5 && p.top < q.bottom - 0.5 && q.top < p.bottom - 0.5)
        problems.push(`table links "${a.textContent.trim()}" and "${b.textContent.trim()}" overlap`);
    }
  }
  // Navigation landmarks that are rendered (Material repeats some, hidden, in its phone drawer): each needs its own
  // name (aria-label or aria-labelledby).
  const names = {};
  for (const el of document.querySelectorAll("nav:not([role]), [role=navigation]")) {
    if (!el.checkVisibility()) continue;
    const by = el.getAttribute("aria-labelledby");
    const name = el.getAttribute("aria-label") || (by && document.getElementById(by)?.textContent.trim()) || "";
    names[name] = (names[name] || 0) + 1;
  }
  for (const [name, n] of Object.entries(names))
    if (n > 1) problems.push(`${n} navigation landmarks named "${name}" (each needs its own name)`);
  return problems;
}
"""


def frozen_versions(site_dir: Path) -> set:
    """The release folders of a versioned site that are no longer maintained: all but dev/ and the "latest" one."""
    listing = site_dir / "versions.json"
    if not listing.is_file():
        return set()                          # a single-version site: everything is current
    return {v["version"] for v in json.loads(listing.read_text()) if v["version"] != "dev" and "latest" not in v["aliases"]}


def axe_problems(browser, pages: list) -> list:
    """axe-core on each page URL at 375 and 1280 px, in light and dark (the palette the site's toggle sets), and at
    320 px (WCAG's reflow width) in light."""
    if not AXE.is_file():
        return [f"axe-core is missing ({AXE}): run `npm --prefix web ci`, or pass --no-axe for a quick local run"]
    source, problems = AXE.read_text(encoding="utf-8"), []
    for width, scheme, palette in AXE_VIEWS:
        context = browser.new_context(viewport={"width": width, "height": 900}, color_scheme=scheme,
                                      reduced_motion="reduce")
        # Off-site requests (badges, the GitHub API) are aborted, as in the main pass: axe checks this site's pages,
        # and a stalled third party would hold `networkidle` past the timeout.
        local = pages[0].split("/")[0] + "//" + pages[0].split("/")[2] + "/" if pages else ""
        context.route("**/*", lambda route: route.continue_() if route.request.url.startswith(local)
                      else route.abort())
        for url in pages:
            page = context.new_page()
            page.goto(url, wait_until="networkidle")
            page.evaluate("s => document.body.setAttribute('data-md-color-scheme', s)", palette)
            page.add_script_tag(content=source)
            problems += [f"{url} ({width} px, {scheme}): axe {v}" for v in page.evaluate(RUN_AXE, [AXE_TAGS, WIDGETS])]
            page.close()
        context.close()
    return problems


KEEP = "?from=smoke#smoke"


class _PageText(HTMLParser):
    """A page's text as a reader sees it (code blocks included, scripts and styles not), and its prose alone: that text
    outside code, preformatted blocks and the TeX source KaTeX keeps in each formula's MathML <annotation>."""

    HIDDEN = ("script", "style")
    NOT_PROSE = ("code", "pre", "kbd", "samp", "annotation")
    PARTS = {"msub": 2, "msup": 2, "mfrac": 2, "mroot": 2, "munder": 2, "mover": 2, "msubsup": 3, "munderover": 3}

    def __init__(self):
        super().__init__(convert_charrefs=True)
        self.text, self.prose, self._open = [], [], {tag: 0 for tag in self.HIDDEN + self.NOT_PROSE}
        self.bad_mathml = []         # (element, children, the formula's TeX)
        self._math = []              # the MathML elements open, each with its count of children so far
        self._wrong, self._tex = [], ""

    def handle_starttag(self, tag, attrs):
        if tag in self._open:
            self._open[tag] += 1
        if tag == "math" or self._math:
            if self._math:
                self._math[-1][1] += 1
            self._math.append([tag, 0])

    def handle_endtag(self, tag):
        if self._open.get(tag):
            self._open[tag] -= 1
        while self._math and tag in (t for t, _ in self._math):
            element, children = self._math.pop()
            if children != self.PARTS.get(element, children):
                self._wrong.append((element, children))
            if element == tag:
                break
        if tag == "math":
            self.bad_mathml += [(element, children, self._tex) for element, children in self._wrong]
            self._wrong, self._tex = [], ""

    def handle_data(self, data):
        if self._open["annotation"]:
            self._tex += data
        if any(self._open[tag] for tag in self.HIDDEN):
            return
        self.text.append(data)
        if not any(self._open[tag] for tag in self.NOT_PROSE):
            self.prose.append(data)


def text_problems(html: str, maths: bool = True) -> list:
    """What a page tells a reader that can't be right, read from its HTML alone (no browser needed).

    `maths=False` skips the raw-`$$` rule, for a release folder: its text comes from its tag, which can't change."""
    reader = _PageText()
    reader.feed(html)
    text, prose = "".join(reader.text), "".join(reader.prose)
    # pip takes `git+https://….git@v1.4.0`; git clone takes `--branch v1.4.0` and reads `….git@v1.4.0` as a repo (#140).
    problems = [f"text: {url}.git@ is not a repository URL (git clone --branch <tag> <url> is)"
                for url in re.findall(r"(\S*)\.git@", text) if "git+" not in url]
    # A rendered formula leaves no `$$` behind; one that wasn't rendered shows its source (#141).
    if maths:
        problems += [f"text: unrendered display maths: {' '.join(m.split())[:80]}"
                     for m in re.findall(r"\$\$.*?(?:\$\$|$)", prose, flags=re.S)]
        # Screen readers read the MathML, so it must say the formula the page shows (#147).
        problems += [f"maths: <{element}> has {children} parts, not {_PageText.PARTS[element]}, in {tex.strip()[:80]}"
                     for element, children, tex in reader.bad_mathml]
    return problems


def deep_link_problems(site_dir: Path) -> list:
    """On a versioned site, every page of the latest release must be reachable at /latest/<page>/, the address to link
    to, and at the old unversioned /<page>/ (README and video links, bookmarks, search results): a redirect stub to it
    at both (tools/versioned_site.py: page_redirects). Static, so it runs without a browser."""
    listing = site_dir / "versions.json"
    if not listing.is_file():
        return []                             # a single-version site: pages live at their own URLs
    latest = next((v["version"] for v in json.loads(listing.read_text()) if "latest" in v["aliases"]), None)
    if latest is None:
        return ["versions.json: no version is marked latest"]
    problems = []
    for page in sorted((site_dir / latest).rglob("index.html")):
        rel = page.parent.relative_to(site_dir / latest)
        if rel == Path("."):
            continue
        target = f"{latest}/{rel.as_posix()}/"
        for stub in (site_dir / "latest" / rel / "index.html", site_dir / rel / "index.html"):
            text = stub.read_text(encoding="utf-8") if stub.is_file() else ""
            if REDIRECT not in text or f"{target}\"" not in text:
                where = stub.parent.relative_to(site_dir).as_posix()
                problems.append(f"/{where}/: not a redirect to /{target} (old and /latest/ links must keep working)")
    return problems


def _own_files_only(base: str, errors: list):
    """A route handler that lets this site's files through and refuses, and records, anything else. (One parameter:
    Playwright calls a handler with a second, the request, when it declares two.)"""
    def handler(route):
        if route.request.url.startswith(base):
            route.continue_()
        else:
            errors.append(f"off-site request: {route.request.url}")
            route.abort()
    return handler


def check_site(site_dir: Path, expect_widgets: bool = False, axe: bool = True) -> list:
    # Imported here, so frozen_versions() can be tested without a browser.
    from playwright.sync_api import sync_playwright

    pages = sorted(site_dir.rglob("index.html"))
    frozen = frozen_versions(site_dir)
    problems = deep_link_problems(site_dir)
    versioned = (site_dir / "versions.json").is_file()
    server, base = serve(site_dir)
    widgets_seen = {tag: 0 for tag in WIDGETS}
    axe_pages = []          # the pages built from this tree (dev/ on a versioned site), for axe
    try:
        with sync_playwright() as pw:
            browser = pw.chromium.launch()
            for html in pages:
                rel = html.relative_to(site_dir).parent.as_posix()
                url = base if rel == "." else f"{base}{rel}/"
                page = browser.new_page(viewport={"width": 1200, "height": 900})
                errors = []
                # A page makes no request to another server (docs/privacy.md): badges are local SVGs and the
                # repository link fetches no stats. Any off-site request is a failure, and it is refused, so a slow
                # third party can't hold "networkidle" open either (Pages run 47916926317 timed out that way).
                page.route("**/*", _own_files_only(base, errors))
                page.on("console", lambda msg: msg.type == "error"
                        and not msg.text.startswith("Failed to load resource")
                        and errors.append(f"console: {msg.text}"))
                page.on("pageerror", lambda exc: errors.append(f"exception: {exc}"))
                stub = REDIRECT in html.read_text(encoding="utf-8")
                # A redirect stub's location.replace() supersedes its own load. When it runs before Chromium has
                # finished that load, the stub's request is reported as net::ERR_ABORTED: the redirect working,
                # not a failure (Pages runs 52894642696, 52896520516). Where the page lands is checked below.
                stub_url = url + KEEP.split("#")[0]
                page.on("requestfailed", lambda req: req.url.startswith(base)
                        and not (stub and req.url == stub_url and req.failure == "net::ERR_ABORTED")
                        and errors.append(f"request failed ({req.failure}): {req.url}"))
                page.on("response", lambda r: r.status >= 400 and r.url.startswith(base)
                        and errors.append(f"HTTP {r.status}: {r.url}"))
                # A redirect is loaded with a query and an anchor, which an old link may carry: both must survive.
                page.goto(url + (KEEP if stub else ""), wait_until="networkidle")
                if stub:
                    if page.url.split("#")[0].split("?")[0] == url:
                        errors.append("redirect page did not redirect")
                    elif not page.url.endswith(KEEP):
                        errors.append(f"redirect lost the query or anchor: landed on {page.url}")
                    problems += [f"{url}: {e}" for e in errors]   # the target's own errors were caught above
                    page.close()
                    continue
                current = rel.split("/")[0] not in frozen
                if current:
                    errors += [f"a11y: {problem}" for problem in page.evaluate(CHECK_PAGE_A11Y)]
                    own = not versioned or rel.split("/")[0] == "dev"   # built from this tree
                    # Only those pages are held to the maths rule, as to axe; clone URLs come from today's site_prep,
                    # so the latest release is held to that one too.
                    errors += text_problems(html.read_text(encoding="utf-8"), maths=own)
                    if own:
                        axe_pages.append(url)
                for tag in WIDGETS:
                    for i, widget in enumerate(page.evaluate(CHECK_WIDGET, tag)):
                        widgets_seen[tag] += 1
                        if not (widget["defined"] and widget["shadow"]):
                            errors.append(f"<{tag}> #{i} did not upgrade (is web/dist/widgets.js loaded?)")
                        elif not widget["drawn"]:
                            errors.append(f"<{tag}> #{i} upgraded but drew nothing on its "
                                          f"{widget['canvases']} canvas(es)")
                        if current and widget.get("shortSliders"):
                            errors.append(f"a11y: <{tag}> #{i} has sliders {widget['shortSliders']} px tall (< 24)")
                        if current and widget.get("unspoken"):
                            errors.append(f"a11y: <{tag}> #{i} has sliders with no spoken value and unit "
                                          f"(aria-valuetext): {widget['unspoken']}")
                problems += [f"{url}: {e}" for e in errors]
                page.close()
            if axe:
                problems += axe_problems(browser, axe_pages)
            browser.close()
    finally:
        server.shutdown()
    print(f"Checked {len(pages)} pages{f' (axe on {len(axe_pages)} x {len(AXE_VIEWS)} views)' if axe else ''}; widgets found: "
          + ", ".join(f"<{tag}> x{n}" for tag, n in widgets_seen.items()))
    if expect_widgets:
        problems += [f"site: no <{tag}> on any page" for tag in REQUIRED if widgets_seen[tag] == 0]
    return problems


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("site_dir", type=Path, nargs="?", default=Path("site"))
    parser.add_argument("--expect-widgets", action="store_true",
                        help="also fail if some widget appears on no page (once they are all embedded)")
    parser.add_argument("--no-axe", action="store_true",
                        help="skip the axe-core pass (quick local runs; CI always runs it)")
    args = parser.parse_args()
    problems = check_site(args.site_dir, args.expect_widgets, axe=not args.no_axe)
    for problem in problems:
        print(f"FAIL {problem}")
    if not problems:
        print("OK: every page loaded without errors, every widget rendered"
              + ("." if args.no_axe else ", and axe found no WCAG 2.2 AA violation."))
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
