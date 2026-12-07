"""Does the docs site's search send a learner to the right page? (headless Chromium, the site's own search box)

    python tools/search_eval.py site                    # print the table
    python tools/search_eval.py site --check 0.60       # exit 1 if fewer than 60 % of queries rank the right page first

Each query is something a learner types, with the page that teaches it. A query counts as a top-1 hit when the first
result is on that page (any section of it), and its reciprocal rank is 1/k for the first result on that page within
the top 10 (0 if it isn't there). Works with both search UIs: Material's search box, and Zensical's search dialog
(opened from `.md-search__button`, rendered in a shadow root; the #66 switch keeps both adapters to compare against the previous site).
Needs Playwright (`pip install playwright && python -m playwright install chromium`).
"""

import argparse
import json
import sys
from pathlib import Path
from urllib.parse import urlparse

from static_server import serve

QUERIES = [  # (what a learner types, the page that should come first)
    ("configuration space", "01_configuration_space/"),
    ("C-space obstacle", "01_configuration_space/"),
    ("Jacobian", "02_forward_kinematics/"),
    ("singularity", "02_forward_kinematics/"),
    ("URDF joint chain", "02_forward_kinematics/"),
    ("inverse kinematics branches", "03_ik_vs_planning/"),
    ("capsule", "04_collision_checking/"),
    ("edge resolution tunnelling", "04_collision_checking/"),
    ("RRT-Connect", "05_sampling_based_planning/"),
    ("RRT*", "05_sampling_based_planning/"),
    ("probabilistic roadmap PRM", "05_sampling_based_planning/"),
    ("shortcutting", "06_path_smoothing/"),
    ("spline fallback", "06_path_smoothing/"),
    ("time parameterization", "07_path_vs_trajectory/"),
    ("TOPP-RA", "08_toppra/"),
    ("controllable set", "08_toppra/"),
    ("jerk limit", "09_ruckig_vs_toppra/"),
    ("feedforward", "10_controllers_and_execution/"),
    ("Seidel linear programming", "A2_seidel_and_linear_programming/"),
    ("k-d tree nearest neighbour", "A3_nearest_neighbours/"),
]

RESULTS_JS = """() => [...document.querySelectorAll('.md-search-result__item > a.md-search-result__link')]
                     .map(a => a.getAttribute('href'))"""
# Zensical: the results list is the one the search input's aria-controls names, inside the dialog's shadow root.
ZENSICAL_RESULTS_JS = """() => {
  const host = [...document.querySelectorAll('*')].find(e => e.shadowRoot?.querySelector('input[name=search]'));
  if (!host) return [];
  const input = host.shadowRoot.querySelector('input[name=search]');
  const list = host.shadowRoot.getElementById(input.getAttribute('aria-controls')) || host.shadowRoot;
  return [...list.querySelectorAll('a[href]')].map(a => new URL(a.getAttribute('href'), location.href).pathname);
}"""


def _page(href: str) -> str:
    """The page a result link points to, relative to the site root (`08_toppra/#6-...` -> `08_toppra/`)."""
    return urlparse(href).path.lstrip("/")


def evaluate(site: Path) -> list:
    from playwright.sync_api import sync_playwright

    server, base_url = serve(site)
    rows = []
    try:
        with sync_playwright() as p:
            browser = p.chromium.launch()
            page = browser.new_page(viewport={"width": 1280, "height": 900})
            page.goto(base_url)
            page.wait_for_load_state("networkidle")
            zensical = page.locator("input.md-search__input").count() == 0
            if zensical:
                page.click(".md-search__button")
                page.wait_for_timeout(500)
            for query, expected in QUERIES:
                if zensical:
                    box = page.locator("input[name=search]")  # Playwright locators pierce the shadow root
                    box.fill("")
                    box.type(query, delay=5)
                    page.wait_for_function(f"({ZENSICAL_RESULTS_JS})().length > 0", timeout=10000)
                else:
                    page.evaluate("document.getElementById('__search').checked = true")
                    box = page.locator("input.md-search__input")
                    box.focus()
                    box.fill("")
                    box.type(query, delay=5)
                    page.wait_for_function("document.querySelector('.md-search-result__meta')?.textContent.trim()",
                                           timeout=10000)
                page.wait_for_timeout(400)
                pages = []
                for href in page.evaluate(ZENSICAL_RESULTS_JS if zensical else RESULTS_JS):
                    target = _page(href)
                    if target not in pages:
                        pages.append(target)
                rank = next((i + 1 for i, target in enumerate(pages[:10]) if target == expected), None)
                rows.append({"query": query, "expected": expected, "first": pages[0] if pages else None,
                             "rank": rank})
            browser.close()
    finally:
        server.shutdown()
    return rows


def summary(rows: list) -> dict:
    n = len(rows)
    return {"queries": n,
            "top1": sum(r["rank"] == 1 for r in rows) / n,
            "top3": sum(bool(r["rank"]) and r["rank"] <= 3 for r in rows) / n,
            "mrr": sum(1 / r["rank"] for r in rows if r["rank"]) / n}


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("site", type=Path)
    parser.add_argument("--check", type=float, metavar="MIN_TOP1", help="fail if top-1 accuracy is below this")
    parser.add_argument("--json", type=Path, help="also write the rows and the summary here")
    args = parser.parse_args(argv)
    rows = evaluate(args.site)
    print(f"{'query':32s} {'expected':36s} {'rank':>4s}  first result")
    for r in rows:
        print(f"{r['query']:32s} {r['expected']:36s} {r['rank'] or '-':>4}  {r['first']}")
    s = summary(rows)
    print(f"\ntop-1 {s['top1']:.0%}  top-3 {s['top3']:.0%}  MRR {s['mrr']:.2f}  ({s['queries']} queries)")
    if args.json:
        args.json.write_text(json.dumps({"summary": s, "rows": rows}, indent=2))
    if args.check is not None and s["top1"] < args.check:
        print(f"FAIL: top-1 accuracy {s['top1']:.0%} is below {args.check:.0%}")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
