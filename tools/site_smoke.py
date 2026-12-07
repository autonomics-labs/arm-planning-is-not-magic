"""Headless smoke test for the built docs site: every page loads cleanly, every widget comes alive.

    python tools/site_prep.py && zensical build --strict && python tools/site_post.py site
    python tools/site_smoke.py site            # needs: pip install playwright && python -m playwright install chromium

For every HTML page in the site it opens the page in headless Chromium (served over HTTP from a
temporary local server, so relative URLs behave as on GitHub Pages) and fails if:
  * the browser logs a console error or an uncaught exception, or any request (script, image,
    stylesheet) fails, e.g. a 404 for the widgets bundle or a figure;
  * a widget element on the page (<cspace-twin>, <planner-stepper>, <toppra-phase-plane>) is not
    upgraded, has no shadow root, or draws nothing (every canvas blank or zero-sized);
  * accessibility regressions that axe-core reported on the live site (WCAG 2.2):
    - a link standing in a table cell is less than 24 px tall, or overlaps another link in its cell (#92);
    - a widget's slider is less than 24 px tall (#93);
    - two navigation landmarks share a name, e.g. Material's unnamed code-block <nav>s (#92).

On a versioned site (tools/versioned_site.py: versions.json at the root):
  * the redirect stubs (/ and /latest/) are checked as redirects: each must land on a page that loads;
  * the accessibility rules run on dev/ and on the version marked "latest" only. Older release folders are frozen
    (built from their tag and never edited again), so a rule added later could never pass there. They still get every
    other check: the page loads, no errors, no broken requests, and the widgets come alive.

Exit code 0 means the site is healthy; the report lists each problem with its page.
"""

import argparse
import json
import sys
from pathlib import Path

from static_server import serve

REDIRECT = "<title>Redirecting</title>"   # tools/versioned_site.py's redirect stubs

# Every widget is checked wherever it appears; --expect-widgets also requires the #45 MVP set on some page.
WIDGETS = ["cspace-twin", "planner-stepper", "toppra-phase-plane", "edge-tunnel", "path-smoothing", "ur5-viewer",
           "jacobian-ellipse", "tracking-controller"]
REQUIRED = ["cspace-twin", "planner-stepper", "toppra-phase-plane"]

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
    results.push({ defined: !!customElements.get(tag), shadow: !!root, canvases: canvases.length, drawn,
                   shortSliders: sliders.filter((h) => h < 24).map((h) => Math.round(h * 10) / 10) });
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


def check_site(site_dir: Path, expect_widgets: bool = False) -> list:
    # Imported here, so frozen_versions() can be tested without a browser.
    from playwright.sync_api import sync_playwright

    pages = sorted(site_dir.rglob("index.html"))
    frozen = frozen_versions(site_dir)
    server, base = serve(site_dir)
    problems = []
    widgets_seen = {tag: 0 for tag in WIDGETS}
    try:
        with sync_playwright() as pw:
            browser = pw.chromium.launch()
            for html in pages:
                rel = html.relative_to(site_dir).parent.as_posix()
                url = base if rel == "." else f"{base}{rel}/"
                page = browser.new_page(viewport={"width": 1200, "height": 900})
                errors = []
                # Only this site's own files count: third-party calls (e.g. Material's GitHub stats, which
                # GitHub rate-limits) would make the check flaky. A broken CDN script still shows up as an
                # uncaught exception, and resource failures are reported by URL below, not by console text.
                page.on("console", lambda msg: msg.type == "error"
                        and not msg.text.startswith("Failed to load resource")
                        and errors.append(f"console: {msg.text}"))
                page.on("pageerror", lambda exc: errors.append(f"exception: {exc}"))
                page.on("requestfailed", lambda req: req.url.startswith(base)
                        and errors.append(f"request failed ({req.failure}): {req.url}"))
                page.on("response", lambda r: r.status >= 400 and r.url.startswith(base)
                        and errors.append(f"HTTP {r.status}: {r.url}"))
                page.goto(url, wait_until="networkidle")
                if REDIRECT in html.read_text(encoding="utf-8"):
                    if page.url.split("#")[0].split("?")[0] == url:
                        errors.append("redirect page did not redirect")
                    problems += [f"{url}: {e}" for e in errors]   # the target's own errors were caught above
                    page.close()
                    continue
                current = rel.split("/")[0] not in frozen
                if current:
                    errors += [f"a11y: {problem}" for problem in page.evaluate(CHECK_PAGE_A11Y)]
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
                problems += [f"{url}: {e}" for e in errors]
                page.close()
            browser.close()
    finally:
        server.shutdown()
    print(f"Checked {len(pages)} pages; widgets found: "
          + ", ".join(f"<{tag}> x{n}" for tag, n in widgets_seen.items()))
    if expect_widgets:
        problems += [f"site: no <{tag}> on any page" for tag in REQUIRED if widgets_seen[tag] == 0]
    return problems


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("site_dir", type=Path, nargs="?", default=Path("site"))
    parser.add_argument("--expect-widgets", action="store_true",
                        help="also fail if some widget appears on no page (once they are all embedded)")
    args = parser.parse_args()
    problems = check_site(args.site_dir, args.expect_widgets)
    for problem in problems:
        print(f"FAIL {problem}")
    if not problems:
        print("OK: every page loaded without errors and every widget rendered.")
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
