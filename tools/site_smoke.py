"""Headless smoke test for the built docs site: every page loads cleanly, every widget comes alive.

    mkdocs build --strict
    python tools/site_smoke.py site            # needs: pip install playwright && python -m playwright install chromium

For every HTML page in the site it opens the page in headless Chromium (served over HTTP from a
temporary local server, so relative URLs behave as on GitHub Pages) and fails if:
  * the browser logs a console error or an uncaught exception, or any request (script, image,
    stylesheet) fails, e.g. a 404 for the widgets bundle or a figure;
  * a widget element on the page (<cspace-twin>, <planner-stepper>, <toppra-phase-plane>) is not
    upgraded, has no shadow root, or draws nothing (every canvas blank or zero-sized).

Exit code 0 means the site is healthy; the report lists each problem with its page.
"""

import argparse
import functools
import http.server
import socketserver
import sys
import threading
from pathlib import Path

from playwright.sync_api import sync_playwright

# Every widget is checked wherever it appears; --expect-widgets also requires the #45 MVP set on some page.
WIDGETS = ["cspace-twin", "planner-stepper", "toppra-phase-plane", "edge-tunnel", "path-smoothing", "ur5-viewer"]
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
    results.push({ defined: !!customElements.get(tag), shadow: !!root, canvases: canvases.length, drawn });
  }
  return results;
}
"""


class QuietHandler(http.server.SimpleHTTPRequestHandler):
    def log_message(self, *args):
        pass


class Server(socketserver.ThreadingTCPServer):
    # A page requests a dozen assets at once; the default listen backlog of 5 resets some of those
    # connections (net::ERR_CONNECTION_RESET), which would show up here as flaky failures.
    request_queue_size = 128
    daemon_threads = True


def serve(directory: Path):
    """Serve `directory` on a free localhost port in a background thread; return (server, base URL)."""
    handler = functools.partial(QuietHandler, directory=str(directory))
    server = Server(("127.0.0.1", 0), handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return server, f"http://127.0.0.1:{server.server_address[1]}/"


def check_site(site_dir: Path, expect_widgets: bool = False) -> list:
    pages = sorted(site_dir.rglob("index.html"))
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
                for tag in WIDGETS:
                    for i, widget in enumerate(page.evaluate(CHECK_WIDGET, tag)):
                        widgets_seen[tag] += 1
                        if not (widget["defined"] and widget["shadow"]):
                            errors.append(f"<{tag}> #{i} did not upgrade (is web/dist/widgets.js loaded?)")
                        elif not widget["drawn"]:
                            errors.append(f"<{tag}> #{i} upgraded but drew nothing on its "
                                          f"{widget['canvases']} canvas(es)")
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
