"""Print the built course, including notebook outputs, as one PDF without an engine plugin.

    python tools/site_pdf.py site --out build/course.pdf

Needs Playwright and Chromium (the same installation as site_smoke.py). Run site_post.py first.
"""

import argparse
import html
from pathlib import Path
from urllib.parse import urljoin, urlparse

import yaml
from bs4 import BeautifulSoup
from playwright.sync_api import sync_playwright
from static_server import serve

ROOT = Path(__file__).resolve().parents[1]
SITE_URL = "https://autonomics-labs.github.io/arm-planning-is-not-magic/latest/"   # pages live under a version
FALLBACKS = {
    "jacobian-ellipse": "figures/02_fk_jacobian.png",
    "ur5-viewer": "figures/03_ik_branches.png",
}
# Every widget in web/src (tests/test_release_assets.py checks): each prints as its fallback figure.
WIDGETS = ("cspace-twin,planner-stepper,edge-tunnel,path-smoothing,toppra-phase-plane,ur5-viewer,jacobian-ellipse,"
           "tracking-controller,trajectory-scrubber,ruckig-vs-toppra")
PRINT_CSS = """
@page { size: A4; margin: 16mm 14mm; }
body { font-family: sans-serif; color: #111; background: white; }
.md-typeset { font-size: 10pt; line-height: 1.5; }
article { break-before: page; }
h1, h2, h3, summary { break-after: avoid; }
img, svg { max-width: 100%; height: auto; }
img { max-height: 230mm; object-fit: contain; }
pre, code { white-space: pre-wrap !important; overflow-wrap: anywhere; }
.highlight, .arithmatex, table { overflow: visible !important; }
details > * { display: block !important; }
.md-content__button, .headerlink, .linenodiv, .linenos { display: none !important; }
table { width: 100%; font-size: 9pt; }
a { color: #283593; }
"""


def nav_pages(node):
    """Markdown page paths in the course's navigation order."""
    if isinstance(node, list):
        for item in node:
            yield from nav_pages(item)
    elif isinstance(node, dict):
        for value in node.values():
            yield from nav_pages(value)
    elif isinstance(node, str) and node.endswith(".md"):
        yield "" if node == "index.md" else node[:-3].removesuffix("/index") + "/"


def book_html(site: Path, base: str, site_url: str, config: Path) -> str:
    """Keep rendered prose/math/plots, make assets absolute, and link pages to the published course."""
    pages = list(nav_pages(yaml.safe_load(config.read_text())["nav"]))
    chapters, contents = [], []
    for index, path in enumerate(pages):
        soup = BeautifulSoup((site / path / "index.html").read_text(), "html.parser")
        article = soup.select_one("article")
        title = article.h1.get_text(" ", strip=True).removesuffix("¶").strip() if article.h1 else path  # no permalink
        contents.append(f'<li><a href="#page-{index}">{html.escape(title)}</a></li>')
        article["id"] = f"page-{index}"
        for widget in article.select(WIDGETS):
            if widget.find("img"):
                widget.unwrap()
            elif widget.name in FALLBACKS:
                image = soup.new_tag("img", src=base + FALLBACKS[widget.name], alt=f"Static figure: {title}")
                widget.replace_with(image)
            else:
                widget.unwrap()
        for details in article.select("details"):
            details["open"] = ""
        for image in article.select("img"):
            image.attrs.pop("loading", None)
            if urlparse(image.get("src", "")).scheme in ("http", "https"):
                image.replace_with(image.get("alt", ""))
        for element in article.select("[src], [srcset], [href]"):
            if element.has_attr("src"):
                element["src"] = urljoin(base + path, element["src"])
            if element.has_attr("srcset"):
                element["srcset"] = ", ".join(urljoin(base + path, part.strip())
                                             for part in element["srcset"].split(","))
            if element.has_attr("href"):
                element["href"] = urljoin(site_url + path, element["href"])
        chapters.append(str(article))
    return (f'<!doctype html><html lang="en"><head><meta charset="utf-8"><title>Arm Planning Is Not Magic</title>'
            f'<link rel="stylesheet" href="{base}assets/katex/katex.min.css">'
            f'<style>{PRINT_CSS}</style></head><body class="md-typeset"><h1>Arm Planning Is Not Magic</h1>'
            f'<h2>Contents</h2><ol>{"".join(contents)}</ol>{"".join(chapters)}'
            f'<script src="{base}assets/katex/katex.min.js"></script>'
            f'<script src="{base}assets/katex/contrib/auto-render.min.js"></script>'
            '<script>renderMathInElement(document.body,{delimiters:[{left:"$$",right:"$$",display:true},{left:"$",right:"$",display:false},'
            '{left:"\\\\[",right:"\\\\]",display:true},{left:"\\\\(",right:"\\\\)",display:false}],'
            'throwOnError:false});</script></body></html>')


def export(site: Path, out: Path, site_url: str, config: Path) -> dict:
    server, base = serve(site)
    try:
        with sync_playwright() as pw:
            browser = pw.chromium.launch()
            page = browser.new_page()
            page.route("**/*", lambda route: route.continue_() if route.request.url.startswith(base)
                       else route.abort())  # PDF needs only bundled assets, even without network access.
            page.set_content(book_html(site, base, site_url.rstrip("/") + "/", config), wait_until="networkidle")
            page.evaluate("document.fonts.ready")
            problems = page.evaluate("""() => ({
              brokenImages: [...document.images].filter(i => i.src.startsWith('http://127.0.0.1') && !i.naturalWidth).map(i => i.src),
              mathErrors: document.querySelectorAll('.katex-error').length,
              math: document.querySelectorAll('.katex').length,
              chapters: document.querySelectorAll('article').length
            })""")
            if problems["brokenImages"] or problems["mathErrors"]:
                raise RuntimeError(problems)
            out.parent.mkdir(parents=True, exist_ok=True)
            page.pdf(path=str(out), print_background=True, prefer_css_page_size=True)
            browser.close()
            return problems
    finally:
        server.shutdown()
        server.server_close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("site", type=Path)
    parser.add_argument("--out", type=Path, default=Path("build/course.pdf"))
    parser.add_argument("--site-url", default=SITE_URL)
    parser.add_argument("--config", type=Path, default=ROOT / "mkdocs.yml")
    args = parser.parse_args()
    if urlparse(args.site_url).scheme not in ("http", "https"):
        parser.error("--site-url must be an HTTP(S) URL")
    result = export(args.site, args.out, args.site_url, args.config)
    print(f"PDF: {args.out} ({args.out.stat().st_size / 1e6:.2f} MB), {result}")


if __name__ == "__main__":
    main()
