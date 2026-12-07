"""Page-load budget for the built docs site: how much each page downloads, and how fast it shows up.

    mkdocs build --strict
    python tools/site_budget.py site                  # report (mobile + desktop)
    python tools/site_budget.py site --check          # also fail when a page goes over budget (CI)
    python tools/site_budget.py site --json out.json  # keep the numbers

Needs: pip install playwright && python -m playwright install chromium.

Each page is served from a local server that gzips text files the way GitHub Pages does, and opened in
headless Chromium twice:

  * desktop: 1350x940 window, no throttling;
  * mobile:  412x823 phone screen, CPU slowed 4x and a "slow 4G" network (150 ms round trip,
    1.6 Mbit/s down), roughly what Lighthouse's mobile run simulates.

For each it reports Largest Contentful Paint (LCP), Total Blocking Time (TBT: the part of every main-thread
task over 50 ms, from first paint until the page settles), Cumulative Layout Shift (CLS), and the bytes
actually transferred: the widgets' JavaScript (assets/widgets/), all of the site's own JavaScript (widgets,
Material, our small scripts), third-party files (KaTeX from unpkg, Google Fonts) and the total. Bytes are
counted twice: when the page has loaded, and again after scrolling to the bottom, because the interactive
widgets only load their code when they come near the screen.

Budgets (--check) are on bytes, which are deterministic; LCP/TBT depend on the machine, so they are only
reported. On the mobile run, every page must stay under BUDGET_KB; a page without <ur5-viewer> must never
fetch the 3D code or the UR5 meshes, even after scrolling; and a widget's fallback figure must not be
downloaded once the widget is live (the docs mark it loading="lazy" and web/src/loader.ts keeps it hidden).
"""

import argparse
import functools
import gzip
import http.server
import json
import re
import socketserver
import sys
import threading
from pathlib import Path

from playwright.sync_api import sync_playwright

# The home page, and the chapters with a widget (lead's list); a page that doesn't exist is skipped.
DEFAULT_PAGES = ["", "01_configuration_space/", "02_forward_kinematics/", "03_ik_vs_planning/",
                 "04_collision_checking/", "05_sampling_based_planning/", "06_path_smoothing/", "08_toppra/"]

# kB transferred (gzip, as served), measured on the mobile profile, after scrolling through the page.
BUDGET_KB = {
    "widget_js_none": 2,         # a page without widgets: only the loader (web/dist/widgets.js)
    "widget_js_2d": 60,          # every 2D widget a page holds, with their shared code
    "widget_js_3d": 300,         # a page with <ur5-viewer> (three.js is most of it)
    "own_js": 110,               # all of the site's own JavaScript on a 2D page (Material's is ~35 kB)
    "total_3d": 1200,            # everything a page with <ur5-viewer> downloads, meshes included
}
WIDGET_JS = "assets/widgets/"
WIDGET_TAGS = ["cspace-twin", "planner-stepper", "edge-tunnel", "path-smoothing", "toppra-phase-plane", "ur5-viewer"]
# Fallback figures of widgets below the first screen (one on screen at load is fetched before any script runs).
FALLBACK_IMAGES = """(tags) => [...document.querySelectorAll(tags.map((t) => t + ' img').join(','))]
  .filter((img) => img.parentElement.getBoundingClientRect().top > innerHeight).map((img) => img.src)"""
THREE_D = re.compile(r"/ur5-scene[^/]*\.js|/ur5-viewer[^/]*\.js|/ur5/meshes/")

PROFILES = {
    "desktop": {"context": {"viewport": {"width": 1350, "height": 940}}, "cpu": 1, "network": None},
    "mobile": {
        "context": {"viewport": {"width": 412, "height": 823}, "device_scale_factor": 2.625,
                    "is_mobile": True, "has_touch": True},
        "cpu": 4,
        "network": {"offline": False, "latency": 150, "downloadThroughput": 1.6e6 / 8,
                    "uploadThroughput": 750e3 / 8},
    },
}

# What GitHub Pages compresses. Meshes (.stl/.dae) and images are sent as they are.
GZIP_TYPES = re.compile(r"^(text/|application/(javascript|json|xml)|image/svg)")

OBSERVE = """
(() => {
  const m = window.__perf = { lcp: 0, fcp: 0, cls: 0, longTasks: [] };
  new PerformanceObserver((l) => { for (const e of l.getEntries()) m.lcp = e.startTime; })
    .observe({ type: "largest-contentful-paint", buffered: true });
  new PerformanceObserver((l) => { for (const e of l.getEntries()) if (e.name === "first-contentful-paint") m.fcp = e.startTime; })
    .observe({ type: "paint", buffered: true });
  new PerformanceObserver((l) => { for (const e of l.getEntries()) if (!e.hadRecentInput) m.cls += e.value; })
    .observe({ type: "layout-shift", buffered: true });
  new PerformanceObserver((l) => { for (const e of l.getEntries()) m.longTasks.push([e.startTime, e.duration]); })
    .observe({ type: "longtask", buffered: true });
})();
"""

SCROLL_THROUGH = """
async () => {
  const step = Math.max(200, Math.floor(innerHeight * 0.8));
  for (let y = 0; y <= document.documentElement.scrollHeight; y += step) {
    scrollTo(0, y);
    await new Promise((r) => setTimeout(r, 120));
  }
}
"""


class GzipHandler(http.server.SimpleHTTPRequestHandler):
    """Static files, gzipped like GitHub Pages when the browser accepts it."""

    def log_message(self, *args):
        pass

    def send_head(self):
        path = Path(self.translate_path(self.path))
        if path.is_dir():
            if not self.path.split("?")[0].endswith("/"):
                return super().send_head()  # the base class redirects /dir to /dir/
            path = path / "index.html"
        ctype = self.guess_type(str(path))
        if not (path.is_file() and GZIP_TYPES.match(ctype) and "gzip" in self.headers.get("Accept-Encoding", "")):
            return super().send_head()
        body = gzip.compress(path.read_bytes(), compresslevel=6, mtime=0)
        self.send_response(200)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Encoding", "gzip")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        return _Body(body)


class _Body:
    def __init__(self, data: bytes):
        self.data = data

    def read(self, *_):
        data, self.data = self.data, b""
        return data

    def close(self):
        pass


class Server(socketserver.ThreadingTCPServer):
    request_queue_size = 128
    daemon_threads = True
    allow_reuse_address = True


def serve(directory: Path):
    server = Server(("127.0.0.1", 0), functools.partial(GzipHandler, directory=str(directory)))
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return server, f"http://127.0.0.1:{server.server_address[1]}/"


def _kb(n: float) -> float:
    return round(n / 1024, 1)


def measure(browser, url: str, base: str, profile: dict) -> dict:
    context = browser.new_context(**profile["context"])
    page = context.new_page()
    cdp = context.new_cdp_session(page)
    cdp.send("Emulation.setCPUThrottlingRate", {"rate": profile["cpu"]})
    if profile["network"]:
        cdp.send("Network.enable")
        cdp.send("Network.emulateNetworkConditions", profile["network"])
    page.add_init_script(OBSERVE)

    requests = []
    page.on("requestfinished", lambda req: requests.append(req))

    def tally() -> dict:
        out = {"widget_js": 0, "own_js": 0, "third_party": 0, "total": 0, "files": [], "three_d": []}
        for req in requests:
            size = req.sizes()["responseBodySize"]  # encoded, i.e. gzipped when the server gzipped it
            own = req.url.startswith(base)
            out["total"] += size
            if not own:
                out["third_party"] += size
            elif req.resource_type == "script":
                out["own_js"] += size
                if req.url[len(base):].startswith(WIDGET_JS):
                    out["widget_js"] += size
            if own and THREE_D.search(req.url):
                out["three_d"].append(req.url[len(base):])
            out["files"].append((req.url[len(base):] if own else req.url, _kb(size)))
        return out

    page.goto(url, wait_until="load")
    page.wait_for_load_state("networkidle")
    page.wait_for_timeout(500)
    perf = page.evaluate("() => window.__perf")
    fallbacks = set(page.evaluate(FALLBACK_IMAGES, WIDGET_TAGS))
    at_load = tally()
    page.evaluate(SCROLL_THROUGH)
    page.wait_for_load_state("networkidle")
    page.wait_for_timeout(800)
    scrolled = tally()
    has_3d = page.evaluate("() => document.querySelectorAll('ur5-viewer').length") > 0
    widgets = page.evaluate(f"() => document.querySelectorAll('{','.join(WIDGET_TAGS)}').length")
    fetched = {req.url for req in requests}
    tbt = sum(max(0.0, d - 50) for start, d in perf["longTasks"] if start >= perf["fcp"])
    context.close()
    return {
        "lcp_ms": round(perf["lcp"]), "fcp_ms": round(perf["fcp"]), "tbt_ms": round(tbt), "cls": round(perf["cls"], 3),
        "has_ur5_viewer": has_3d, "widgets": widgets,
        "fallbacks_fetched": sorted(u[len(base):] for u in fallbacks & fetched),
        "load_kb": {k: _kb(at_load[k]) for k in ("widget_js", "own_js", "third_party", "total")},
        "scrolled_kb": {k: _kb(scrolled[k]) for k in ("widget_js", "own_js", "third_party", "total")},
        "three_d_files": scrolled["three_d"],
        "files_scrolled": scrolled["files"],
    }


def check(page: str, r: dict) -> list:
    kb, problems = r["scrolled_kb"], []

    def over(value, budget, what):
        if value > BUDGET_KB[budget]:
            problems.append(f"{value} kB {what} (budget {BUDGET_KB[budget]})")

    if r["has_ur5_viewer"]:
        over(kb["widget_js"], "widget_js_3d", "of widget JavaScript")
        over(kb["total"], "total_3d", "in all")
    else:
        over(kb["widget_js"], "widget_js_2d" if r["widgets"] else "widget_js_none", "of widget JavaScript")
        over(kb["own_js"], "own_js", "of the site's own JavaScript")
        if r["three_d_files"]:
            problems.append(f"fetched 3D code/meshes without a <ur5-viewer>: {', '.join(r['three_d_files'][:3])}")
    if r["fallbacks_fetched"]:
        problems.append(f"downloaded a live widget's fallback figure: {', '.join(r['fallbacks_fetched'])}")
    return [f"/{page} (mobile): {p}" for p in problems]


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("site_dir", type=Path, nargs="?", default=Path("site"))
    parser.add_argument("--pages", nargs="*", default=DEFAULT_PAGES, help="site paths, e.g. 03_ik_vs_planning/")
    parser.add_argument("--profiles", nargs="*", default=["mobile", "desktop"], choices=list(PROFILES))
    parser.add_argument("--check", action="store_true", help="exit 1 if a page is over budget (mobile numbers)")
    parser.add_argument("--json", type=Path, help="write every measurement here")
    args = parser.parse_args()

    pages = [p for p in args.pages if (args.site_dir / p / "index.html").is_file()]
    server, base = serve(args.site_dir)
    results, problems = {}, []
    try:
        with sync_playwright() as pw:
            browser = pw.chromium.launch()
            for profile in args.profiles:
                for page in pages:
                    r = measure(browser, base + page, base, PROFILES[profile])
                    results[f"{profile}:/{page}"] = r
                    if profile == "mobile" and args.check:
                        problems += check(page, r)
            browser.close()
    finally:
        server.shutdown()

    print("kB transferred (gzip as served) at load / after scrolling to the bottom")
    print(f"{'page':30} {'profile':8} {'LCP ms':>7} {'TBT ms':>7} {'CLS':>6} {'widget JS':>13} {'own JS':>13} "
          f"{'3rd party':>13} {'total':>15}")
    for key, r in results.items():
        profile, page = key.split(":", 1)
        cols = " ".join(f"{r['load_kb'][k]:>6}/{r['scrolled_kb'][k]:<{w}}" for k, w in
                        (("widget_js", 6), ("own_js", 6), ("third_party", 6), ("total", 8)))
        print(f"{page:30} {profile:8} {r['lcp_ms']:>7} {r['tbt_ms']:>7} {r['cls']:>6} {cols}")
    if args.json:
        args.json.write_text(json.dumps({"budget_kb": BUDGET_KB, "results": results}, indent=1))
    for problem in problems:
        print(f"OVER BUDGET {problem}")
    if args.check and not problems:
        print("OK: every page is within its budget.")
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
