"""Page-load budget for the built docs site: how much each page downloads, and how fast it shows up.

    python tools/site_prep.py && zensical build --strict && python tools/site_post.py site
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
Zensical, our small scripts), third-party files (KaTeX from unpkg, Google Fonts) and the total. Bytes are
counted twice: when the page has loaded, and again after a reader has gone through the whole page, because images
and the interactive widgets only load when they come near the screen. "Gone through" means every image a reader
would see has finished downloading and every widget on the page has loaded its code (READ_THROUGH), not just that the
page was scrolled: a quick scroll on a slowed phone lets lazy images leave the screen before they start, and which
ones depends on the layout, so the total used to swing by ~100 kB between builds of the same content.

Budgets (--check) are on bytes, which are deterministic; LCP/TBT depend on the machine, so they are only
reported. On the mobile run, every page must stay under BUDGET_KB; a page without <ur5-viewer> must never
fetch the 3D code or the UR5 meshes, even after scrolling; and a widget's fallback figure must not be
downloaded once the widget is live (the docs mark it loading="lazy" and web/src/loader.ts keeps it hidden).
"""

import argparse
import json
import re
import sys
import time
from pathlib import Path

from playwright.sync_api import sync_playwright
from static_server import serve

# The home page and chapters 01-10; a page that doesn't exist is skipped.
DEFAULT_PAGES = ["", "01_configuration_space/", "02_forward_kinematics/", "03_ik_vs_planning/",
                 "04_collision_checking/", "05_sampling_based_planning/", "06_path_smoothing/",
                 "07_path_vs_trajectory/", "08_toppra/", "09_ruckig_vs_toppra/", "10_controllers_and_execution/"]

# kB transferred (gzip, as served), measured on the mobile profile, after scrolling through the page.
# Set for the site with system fonts and KaTeX served from the site (arm-perf-2-site-performance): with Google Fonts
# and a KaTeX CDN, the third-party cap fails every page.
BUDGET_KB = {
    "widget_js_none": 2.5,       # a page without widgets: only the loader (web/dist/widgets.js, 2.05 kB today; it
                                # names each widget's hashed chunk, so any widget change moves it by a few bytes)
    "widget_js_2d": 30,          # every 2D widget a page holds, with their shared code (largest today: ch05, 23 kB)
    "widget_js_3d": 260,         # a page with <ur5-viewer> (three.js is most of it; 236 kB today)
    "own_js": 170,               # Zensical classic adds ~22 kB gzip vs Material; owner-approved #66 switch.
                                # KaTeX ~75 kB and widget/total/third-party limits stay budgeted separately.
    "third_party": 10,           # everything else from other servers (today the Colab badge, 1.5 kB)
    "total": 650,                # everything a page without <ur5-viewer> downloads (largest today: ch04, ~560 kB)
    "total_3d": 1000,            # everything a page with <ur5-viewer> downloads, meshes included (908 kB today)
}
# The home page shows the README's gallery of screenshots under the hero, and its status badges (shields.io, Colab).
PAGE_BUDGET_KB = {"": {"total": 900, "third_party": 20}}
# Layout shift while a reader goes through the page, and when they jump straight to each widget (a link to a section)
# so it goes live on screen: CLS as web-vitals counts it. 0.1 is web-vitals' "good". At load it was already near 0;
# jumping to ch02's widgets on a phone scored 1.72 (the persona pre-flight).
CLS_BUDGET = 0.1
# Responses whose size is set by someone else's live API, not by what we ship, are listed but not budgeted.
# Material's repository widget asks the GitHub API for the repo's stars and latest release on every page: the
# answer is the release notes when the API serves us, or a 1 kB error when this IP is rate-limited (shared CI
# runners often are), so the same build measured 3.9 kB or 10.4 kB "from other servers". The badges and the
# Colab badge we embed are fixed files and stay counted.
UNBUDGETED = ("https://api.github.com/",)
WIDGET_JS = "assets/widgets/"
WIDGET_TAGS = list(json.loads((Path(__file__).resolve().parents[1] / "web" / "src" / "widgets.json").read_text(encoding="utf-8")))   # the one list of widgets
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

OBSERVE = """
(() => {
  const m = window.__perf = { lcp: 0, fcp: 0, cls: 0, longTasks: [], shifts: [] };
  new PerformanceObserver((l) => { for (const e of l.getEntries()) m.lcp = e.startTime; })
    .observe({ type: "largest-contentful-paint", buffered: true });
  new PerformanceObserver((l) => { for (const e of l.getEntries()) if (e.name === "first-contentful-paint") m.fcp = e.startTime; })
    .observe({ type: "paint", buffered: true });
  new PerformanceObserver((l) => { for (const e of l.getEntries()) if (!e.hadRecentInput) { m.cls += e.value; m.shifts.push([e.startTime, e.value]); } })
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

# What a reader who goes through the whole page downloads, whatever the timing (run after SCROLL_THROUGH):
#   * every lazy image that is rendered is brought into view and waited for, until it loads or fails. Images that
#     aren't rendered (a live widget's fallback, which its shadow root doesn't show; anything hidden) are left alone,
#     as a reader never downloads them;
#   * every widget on the page is brought into view and waited for until its element is defined, i.e. its code loaded.
# Each wait gives up after WAIT_MS, so a broken image or widget can't hang the run.
WAIT_MS = 20000
# A reader who follows a link to a section jumps there: no scrolling past the widget first, so its code is still on
# its way when it comes on screen. Each widget, from a fresh load, then wait until it is live and has drawn.
JUMP_TO_WIDGETS = """
async ([tags, waitMs]) => {
  // Live and drawn: defined, and its shadow content (if it has any) taller than a line. The 3D viewer is defined
  // seconds before its scene arrives, and that late growth is what this pass is for.
  const drawn = (el) => {
    if (!customElements.get(el.localName)) return false;
    if (!el.shadowRoot) return true;
    const top = el.getBoundingClientRect().top;
    return [...el.shadowRoot.children].some((child) => child.getBoundingClientRect().bottom - top > 50);
  };
  for (const el of document.querySelectorAll(tags.join(","))) {
    el.scrollIntoView({ block: "center" });
    const end = performance.now() + waitMs;
    while (performance.now() < end && !drawn(el)) await new Promise((r) => setTimeout(r, 50));
    await new Promise((r) => setTimeout(r, 400));
  }
}
"""
READ_THROUGH = """
async ([tags, waitMs]) => {
  const giveUp = () => new Promise((r) => setTimeout(r, waitMs));
  const rendered = (el) => el.getClientRects().length > 0;
  for (const img of document.querySelectorAll('img[loading="lazy"]')) {
    if (!rendered(img) || img.complete) continue;            // hidden, or already loaded (or failed)
    img.scrollIntoView({ block: "center" });
    await Promise.race([giveUp(), new Promise((r) => {
      img.addEventListener("load", r, { once: true });
      img.addEventListener("error", r, { once: true });
    })]);
  }
  for (const el of document.querySelectorAll(tags.join(","))) {
    if (customElements.get(el.localName)) continue;
    el.scrollIntoView({ block: "center" });
    await Promise.race([giveUp(), customElements.whenDefined(el.localName)]);
  }
  scrollTo(0, document.documentElement.scrollHeight);
}
"""


def _kb(n: float) -> float:
    return round(n / 1024, 1)


def _profiled_page(browser, profile: dict):
    """A fresh context (cold cache) and page with the profile's screen, CPU and network, observing the page's vitals."""
    context = browser.new_context(**profile["context"])
    page = context.new_page()
    cdp = context.new_cdp_session(page)
    cdp.send("Emulation.setCPUThrottlingRate", {"rate": profile["cpu"]})
    if profile["network"]:
        cdp.send("Network.enable")
        cdp.send("Network.emulateNetworkConditions", profile["network"])
    page.add_init_script(OBSERVE)
    return context, page


def jump_cls(browser, url: str, profile: dict) -> float:
    """CLS (session windows) for a reader who jumps straight to each widget from a fresh load."""
    context, page = _profiled_page(browser, profile)
    try:
        page.goto(url, wait_until="load")
        page.evaluate(JUMP_TO_WIDGETS, [WIDGET_TAGS, WAIT_MS])
        return session_cls(page.evaluate("() => window.__perf.shifts"))
    finally:
        context.close()


def measure(browser, url: str, base: str, profile: dict, prefix: str = "", jump: bool = True) -> dict:
    context, page = _profiled_page(browser, profile)

    requests, in_flight = [], set()
    page.on("request", lambda req: in_flight.add(req))
    page.on("requestfinished", lambda req: (in_flight.discard(req), requests.append(req)))
    page.on("requestfailed", lambda req: in_flight.discard(req))

    def settle(quiet_ms: int = 500, timeout_ms: int = 120_000) -> None:
        """Wait until no request has been in flight for ``quiet_ms``. Playwright's "networkidle" can't do this after
        the first load: it resolves at once if the page has already been idle once, so a big image still on its
        way after the scroll used to go uncounted (which one depended on the layout: the flaky totals)."""
        deadline, quiet_since = time.monotonic() + timeout_ms / 1000, None
        while time.monotonic() < deadline:
            if in_flight:
                quiet_since = None
            elif quiet_since is None:
                quiet_since = time.monotonic()
            elif time.monotonic() - quiet_since >= quiet_ms / 1000:
                return
            page.wait_for_timeout(50)

    def tally() -> dict:
        out = {"widget_js": 0, "own_js": 0, "third_party": 0, "total": 0, "files": [], "three_d": []}
        for req in requests:
            size = req.sizes()["responseBodySize"]  # encoded, i.e. gzipped when the server gzipped it
            own = req.url.startswith(base)
            if req.url.startswith(UNBUDGETED):
                out["files"].append((req.url, _kb(size)))
                continue
            out["total"] += size
            if not own:
                out["third_party"] += size
            elif req.resource_type == "script":
                out["own_js"] += size
                path = req.url[len(base):]
                rel = path[len(prefix):] if prefix and path.startswith(prefix) else path
                if rel.startswith(WIDGET_JS):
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
    page.evaluate(READ_THROUGH, [WIDGET_TAGS, WAIT_MS])
    settle()
    scrolled = tally()
    shifts = page.evaluate("() => window.__perf.shifts")
    has_3d = page.evaluate("() => document.querySelectorAll('ur5-viewer').length") > 0
    widgets = page.evaluate(f"() => document.querySelectorAll('{','.join(WIDGET_TAGS)}').length")
    fetched = {req.url for req in requests}
    tbt = sum(max(0.0, d - 50) for start, d in perf["longTasks"] if start >= perf["fcp"])
    context.close()
    return {
        "cls_jump": round(jump_cls(browser, url, profile), 3) if widgets and jump else 0.0,
        "lcp_ms": round(perf["lcp"]), "fcp_ms": round(perf["fcp"]), "tbt_ms": round(tbt), "cls": round(perf["cls"], 3),
        "cls_reading": round(session_cls(shifts), 3),
        "has_ur5_viewer": has_3d, "widgets": widgets,
        "fallbacks_fetched": sorted(u[len(base):] for u in fallbacks & fetched),
        "load_kb": {k: _kb(at_load[k]) for k in ("widget_js", "own_js", "third_party", "total")},
        "scrolled_kb": {k: _kb(scrolled[k]) for k in ("widget_js", "own_js", "third_party", "total")},
        "three_d_files": scrolled["three_d"],
        "files_scrolled": scrolled["files"],
    }


def session_cls(shifts: list) -> float:
    """CLS as web-vitals counts it: layout shifts grouped into sessions (each shift less than 1 s after the one before,
    a session at most 5 s long), and the largest session's sum. `shifts` is [[start ms, value], ...]."""
    best = current = 0.0
    first = last = None
    for start, value in sorted(shifts):
        if last is not None and start - last < 1000 and start - first < 5000:
            current += value
        else:
            current, first = value, start
        last = start
        best = max(best, current)
    return best


def check(page: str, r: dict) -> list:
    kb, problems = r["scrolled_kb"], []
    budgets = {**BUDGET_KB, **PAGE_BUDGET_KB.get(page, {})}

    def over(value, budget, what):
        if value > budgets[budget]:
            problems.append(f"{value} kB {what} (budget {budgets[budget]})")

    over(kb["third_party"], "third_party", "from other servers")

    if r["has_ur5_viewer"]:
        over(kb["widget_js"], "widget_js_3d", "of widget JavaScript")
        over(kb["total"], "total_3d", "in all")
    else:
        over(kb["widget_js"], "widget_js_2d" if r["widgets"] else "widget_js_none", "of widget JavaScript")
        over(kb["own_js"], "own_js", "of the site's own JavaScript")
        over(kb["total"], "total", "in all")
        if r["three_d_files"]:
            problems.append(f"fetched 3D code/meshes without a <ur5-viewer>: {', '.join(r['three_d_files'][:3])}")
    if r["fallbacks_fetched"]:
        problems.append(f"downloaded a live widget's fallback figure: {', '.join(r['fallbacks_fetched'])}")
    for value, how in ((r.get("cls_reading", 0.0), "reading the page through"), (r.get("cls_jump", 0.0), "jumping to each widget")):
        if value > CLS_BUDGET:
            problems.append(f"layout shift {value} {how} (budget {CLS_BUDGET}): a widget that goes live isn't the "
                            "height web/src/widget-heights.ts reserves for it")
    return [f"/{page} (mobile): {p}" for p in problems]


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("site_dir", type=Path, nargs="?", default=Path("site"))
    parser.add_argument("--pages", nargs="*", default=DEFAULT_PAGES, help="site paths, e.g. 03_ik_vs_planning/")
    parser.add_argument("--prefix", default="", help="version folder inside site_dir, e.g. dev/ (default: root)")
    parser.add_argument("--profiles", nargs="*", default=["mobile", "desktop"], choices=list(PROFILES))
    parser.add_argument("--check", action="store_true", help="exit 1 if a page is over budget (mobile numbers)")
    parser.add_argument("--json", type=Path, help="write every measurement here")
    args = parser.parse_args()

    prefix = args.prefix.strip("/") + "/" if args.prefix.strip("/") else ""
    pages = [p for p in args.pages if (args.site_dir / f"{prefix}{p}" / "index.html").is_file()]
    if not pages:   # a wrong --prefix or a moved site must not pass --check having measured nothing
        parser.error(f"none of the pages exist under {args.site_dir / prefix}: is the site built, and the prefix right?")
    server, base = serve(args.site_dir, gzip=True)
    results, problems = {}, []
    try:
        with sync_playwright() as pw:
            browser = pw.chromium.launch()
            for profile in args.profiles:
                for page in pages:
                    r = measure(browser, base + prefix + page, base, PROFILES[profile], prefix=prefix)
                    results[f"{profile}:/{page}"] = r
                    if profile == "mobile" and args.check:
                        problems += check(page, r)
            browser.close()
    finally:
        server.shutdown()

    print("kB transferred (gzip as served) at load / after scrolling to the bottom")
    print(f"{'page':30} {'profile':8} {'LCP ms':>7} {'TBT ms':>7} {'CLS':>6} {'read/jump':>11} {'widget JS':>13} {'own JS':>13} "
          f"{'3rd party':>13} {'total':>15}")
    for key, r in results.items():
        profile, page = key.split(":", 1)
        cols = " ".join(f"{r['load_kb'][k]:>6}/{r['scrolled_kb'][k]:<{w}}" for k, w in
                        (("widget_js", 6), ("own_js", 6), ("third_party", 6), ("total", 8)))
        print(f"{page:30} {profile:8} {r['lcp_ms']:>7} {r['tbt_ms']:>7} {r['cls']:>6} {str(r.get('cls_reading', 0.0)) + '/' + str(r.get('cls_jump', 0.0)):>11} {cols}")
    if args.json:
        args.json.write_text(json.dumps({"budget_kb": BUDGET_KB, "results": results}, indent=1))
    for problem in problems:
        print(f"OVER BUDGET {problem}")
    if args.check and not problems:
        print("OK: every page is within its budget.")
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
