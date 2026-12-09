"""Draft lecture slides and print a lab handout from a chapter page (the instructor kit; see instructor/README.md).

    python tools/teaching_materials.py deck docs/01_configuration_space.md -o ../decks/01_configuration_space.md
    python tools/teaching_materials.py handout docs/01_configuration_space.md -o lab01.html [--pdf lab01.pdf]
    python tools/teaching_materials.py handout --all -o build/handouts [--pdf]

deck: a Marp (https://marp.app) Markdown deck. A starting point to edit, not a mirror of the chapter: the goals, one
slide per section (its opening sentence and up to two stand-alone points; the full section text in the speaker
notes), each "Break it" experiment as a "Predict first" slide (the outcome in the notes), each "Check your
understanding" question on its own slide (the answer in the notes) and the exercises with their check command. A
section with a widget shows the live widget in Marp's HTML export (`--html`) and its figure in PDF/PNG exports.
Render: npx @marp-team/marp-cli@4.5.1 --no-stdin --html deck.md -o deck.html   (or --pdf; Marp needs a Chromium).

handout: a two-page A4 lab sheet. Front: the goals, a two-minute machine check, and each experiment as change /
my prediction (written before running) / what I saw. Back: the quiz questions with room to answer (answers are NOT
printed: they are in the chapter and the deck's notes) and the exercises. --pdf prints it with Playwright's Chromium.
"""

import argparse
import html
import os
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
DOCS = ROOT / "docs"
CHAPTER = re.compile(r"(\d\d)_[a-z0-9_]+\.md")
SITE = "https://autonomics-labs.github.io/arm-planning-is-not-magic"


def _major() -> str:
    """This checkout's major version ("1" for 1.4.1), from pyproject.toml."""
    found = re.search(r'^version = "(\d+)\.', (ROOT / "pyproject.toml").read_text(encoding="utf-8"), re.M)
    return found.group(1) if found else "1"


# The site is versioned: the bundle lives in the release's major version folder (/v1/ for 1.x, which keeps serving
# 1.x after 2.0 ships, as tools/release_assets.py's site_url says). /latest/ only redirects pages, and the
# unversioned path is a 404 (#143).
WIDGETS = f"{SITE}/v{_major()}/assets/widgets/widgets.js"
SKIP = {"Run it", "Check yourself", "What Comes Next", "At a glance", "Further reading"}
NOTE_MAX = 1800


# --- reading a chapter --------------------------------------------------------------------------------------------

def strip_md(text: str) -> str:
    """Links become their text; whitespace collapses."""
    text = re.sub(r"\[([^\]]+)\]\([^)]+\)", r"\1", text)
    return re.sub(r"\s+", " ", text).strip()


def first_sentence(par: str, limit: int = 150) -> str:
    par = strip_md(par)
    found = re.match(r"(.+?[.!?:])(\s|$)", par)
    sentence = found.group(1) if found else par
    return sentence if len(sentence) <= limit else sentence[: limit - 1].rsplit(" ", 1)[0] + "…"


def sections(text: str) -> dict:
    """'## Heading' -> body, in order; a leading 'N. ' is dropped from the heading."""
    out = {}
    for part in re.split(r"^## ", text, flags=re.M)[1:]:
        head, _, body = part.partition("\n")
        out[re.sub(r"^\d+\.\s*", "", head).strip()] = body
    return out


def blocks(body: str) -> list:
    """A section as (kind, text) blocks: p, li, math, code, widget, img."""
    out, buf, lines, i = [], [], body.splitlines(), 0

    def flush():
        if buf:
            out.append(("p", " ".join(buf)))
            buf.clear()

    while i < len(lines):
        line = lines[i]
        if line.strip() == "$$":
            flush()
            j = next((k for k in range(i + 1, len(lines)) if lines[k].strip() == "$$"), i)
            out.append(("math", "\n".join(ln.strip() for ln in lines[i: j + 1])))
            i = j + 1
            continue
        if line.startswith("```"):
            flush()
            j = next((k for k in range(i + 1, len(lines)) if lines[k].startswith("```")), len(lines) - 1)
            out.append(("code", "\n".join(lines[i: j + 1])))
            i = j + 1
            continue
        if re.match(r"<[a-z]+-[a-z-]+[\s>]", line):
            flush()
            out.append(("widget", line))
        elif re.match(r"!\[", line.strip()):
            flush()
            out.append(("img", line.strip()))
        elif re.match(r"\s*(?:[-*+]|\d+\.)\s+", line):
            flush()
            out.append(("li", re.sub(r"^\s*(?:[-*+]|\d+\.)\s+", "", line)))
        elif not line.strip() or line.startswith(("#", "---", "<", "|")):
            flush()
        else:
            buf.append(line.lstrip("> ").strip())
        i += 1
    flush()
    return out


def experiments(run_it: str) -> list:
    """The numbered "Break it" items of a chapter's "Run it" tip box, in either house style:
    '**Name.** ... **Predict** ... **You should see** ...' or '**Change:** ... **Predict:** ... **Then run:** `cmd`
    **You should see:** ...'."""
    parts = run_it.split("> [!TIP]", 1)
    if len(parts) < 2:
        return []
    tip = parts[1].split("\n\n", 1)[0] if "\n\n" in parts[1] else parts[1]
    out = []
    for number, item in enumerate(re.split(r"\n>\s*\d+\.\s+", tip)[1:], 1):
        item = re.split(r"\n>\s*\n", item)[0]  # the item ends at the box's next paragraph (e.g. "Bonus: ...")
        item = re.sub(r"\n>\s*", " ", item)

        def label(name, item=item):
            return re.search(rf"\*\*{name}:?\*\*:?\s*(.+?)(?=\*\*[A-Z][a-z ]+:?\*\*|$)", item)

        change, predict, see = label("Change"), label("Predict"), label("You should see")
        name = re.match(r"\*\*(?!Change)(.+?)\*\*", item)
        head = re.split(r"\*\*(?:Predict|You should see|Then run)", item)[0]  # the change, before the outcome
        spans = [c.strip() for c in re.findall(r"`([^`]+)`", head)]
        code = next((c for c in spans if "=" in c and not c.startswith("python -c")), None) or next(
            (c for c in spans if c.startswith(("python ", "--"))), None)
        words = None
        if change:  # "**Change:** <what to change, in words>"
            words = first_sentence(re.split(r"\*\*", change.group(1))[0], 130).rstrip(".")
        elif code and len(code) > 90:
            words = "Run the script in the chapter's Break-it box"
        elif not code:
            words = "See the chapter's Break-it box"
        title = name.group(1).rstrip(".:") if name else f"Experiment {number}"
        out.append({"name": title, "change": f"`{code}`" if words is None else words,
                    "predict": strip_md(predict.group(1)) if predict else "",
                    "see": strip_md(see.group(1)) if see else ""})
    return out


def quiz(text: str) -> list:
    """(question, answer) for each "Check your understanding" item."""
    return [(html.unescape(q), strip_md(a)) for q, a in
            re.findall(r"<summary><strong>(.+?)</strong></summary>\s*(.+?)\s*</details>", text, re.S)]


def _run_command(run_it: str) -> str:
    """What the lab runs: the chapter's notebook, else its first demo command, else its first tool (chapter 12)."""
    commands = [ln.split("#")[0].strip() for ln in run_it.splitlines()]
    return next((c for c in commands if c.startswith("jupyter notebook ")), "") or next(
        (c for c in commands if c.startswith("python demos/")), "") or next(
        (c for c in commands if c.startswith("python tools/")), "")


def chapter(path: Path) -> dict:
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import site_prep

    # The chapters' ```math fences and $`...`$ (written for GitHub) as the $$ and $ the slides' KaTeX renders.
    text = site_prep._github_math(path.read_text(encoding="utf-8"))
    secs = sections(text)
    glance = secs.get("At a glance", "")
    return {
        "nn": CHAPTER.match(path.name).group(1),
        "file": path.name,
        "title": re.search(r"^# (.+)$", text, re.M).group(1).strip(),
        "tagline": (re.search(r"^> (?!\[!)(.+)$", text, re.M) or [None, ""])[1],
        "goals": [strip_md(ln[2:]) for ln in glance.splitlines() if ln.startswith("- ") and "Time:" not in ln],
        "time": strip_md(next((ln[2:] for ln in glance.splitlines() if "Time:" in ln), "")),
        "sections": secs,
        "experiments": experiments(secs.get("Run it", "")),
        "run": _run_command(secs.get("Run it", "")),
        "quiz": quiz(text),
        "exercises": [x.rstrip(".") for x in re.findall(r"^\d+\.\s+\*\*(.+?)\*\*", secs.get("Exercises", ""), re.M)],
    }


# --- deck -----------------------------------------------------------------------------------------------------------

def _notes(text: str) -> str:
    text = strip_md(text).replace("--", "–")
    return f"\n<!--\n{text[:NOTE_MAX]}{'…' if len(text) > NOTE_MAX else ''}\n-->\n"


def _section_slide(title: str, body: str, assets: str) -> str:
    bs = blocks(body)
    lead = [x for x in (first_sentence(t) for k, t in bs if k == "p") if not x.endswith(":")][:1]
    items = [first_sentence(t) for k, t in bs if k == "li" and len(t.split()) >= 4 and not t.rstrip().endswith(":")]
    points = [x for x in lead + items if not x.endswith(":")][:3]
    math = next((t for k, t in bs if k == "math"), "")
    widget = next((t for k, t in bs if k == "widget"), "")
    img = next((t for k, t in bs if k == "img"), "")
    out = [f"## {title}", ""]
    if widget:  # the widget fills the slide; its words go to the speaker notes
        widget = widget.replace('src="figures/', f'src="{assets}/figures/')
        out += ["<!-- _class: widget -->", f'<div class="frame">{widget}</div>', ""]
        points = []
    out += [f"- {p}" for p in points] + [""]
    if math and not widget:
        out += [math, ""]
    if img and not widget and not math:
        out += [re.sub(r"\]\((?:\.\./docs/)?figures/", f"]({assets}/figures/", img).replace("![", "![h:330 ", 1), ""]
    # The notes keep the section's words and its display maths (as TeX), so a formula the slide doesn't show is
    # still in the deck.
    return "\n".join(out) + _notes(" ".join(t for k, t in bs if k in ("p", "li", "math")))


def assets_for(out: Path | None) -> str:
    """The docs folder (for figures) as a deck at `out` links it: relative to the deck's folder, wherever that is.
    With no `out` (the deck is printed), relative to the current folder."""
    try:
        return Path(os.path.relpath(DOCS, (out.parent if out else Path()).resolve())).as_posix()
    except ValueError:      # on Windows, a deck on another drive: no relative path there
        return DOCS.as_posix()


def deck(path: Path, assets: str = "../../docs", widgets: str = WIDGETS) -> str:
    ch = chapter(path)
    out = [
        "---", "marp: true", "theme: default", "paginate: true", "math: katex", "size: 16:9", "html: true",
        f"footer: '{ch['title']} · Arm Planning Is Not Magic'",
        "style: |",
        "  section { font-size: 28px; }",
        "  section.predict { background: #fff8e1; }",
        "  section.quiz h3 { font-size: 44px; margin-top: 2em; }",
        "  section.widget { padding-top: 30px; }",
        "  section.widget h2 { margin: 0 0 10px; }",
        "  section.widget .frame > * { display: block; max-width: 760px; margin: 0 auto; zoom: 0.72; }",
        "---", "",
        f"<!-- Generated from docs/{ch['file']} by tools/teaching_materials.py: a draft to edit, not a mirror. -->",
        "", "<!-- _class: lead -->", f"# {ch['title']}", "",
    ]
    if ch["tagline"]:
        out += [f"*{ch['tagline']}*", ""]
    if widgets:  # live widgets in the HTML export; PDF/PNG exports show each widget's fallback figure
        out += [f'<script type="module" src="{widgets}"></script>', ""]
    for name, body in ch["sections"].items():
        if name == "At a glance":
            out += ["---", "", "## By the end of this session you can", ""]
            out += [f"- {g}" for g in ch["goals"]] + [_notes(ch["time"])]
        elif name == "Run it":
            for x in ch["experiments"]:
                out += ["---", "", "<!-- _class: predict -->", f"## Predict first: {x['name']}", "",
                        f"Change: {x['change']}", ""]
                out += [f"**Predict: {x['predict']}**", ""] if x["predict"] else []
                out += ["*Write your prediction down. Then run it.*", _notes("You should see: " + x["see"])]
        elif name == "Check your understanding":
            for q, a in ch["quiz"]:
                out += ["---", "", "<!-- _class: quiz -->", "## Check your understanding", "", f"### {q}",
                        _notes("Answer: " + a)]
        elif name == "Exercises":
            out += ["---", "", "## Exercises", ""]
            out += [f"{i}. {x}" for i, x in enumerate(ch["exercises"], 1)]
            out += ["", f"Check your code: `python -m exercises check {ch['nn']}`", ""] if has_checks(ch["nn"]) else [""]
        elif name not in SKIP and body.strip():
            out += ["---", "", _section_slide(name, body, assets)]
    return "\n".join(out).rstrip() + "\n"


# --- handout --------------------------------------------------------------------------------------------------------

CSS = """
@page { size: A4; margin: 14mm 15mm; }
body { font: 10.5pt/1.4 -apple-system, "Segoe UI", Roboto, sans-serif; color: #111; }
h1 { font-size: 17pt; margin: 0 0 2mm; } h2 { font-size: 12pt; margin: 5mm 0 2mm; border-bottom: 0.4mm solid #333; }
.meta { color: #444; margin-bottom: 3mm; } .goals li { margin: 0.6mm 0; }
code, pre { font: 9pt ui-monospace, Menlo, monospace; } pre { background: #f3f3f3; padding: 2mm; margin: 1mm 0; }
table { width: 100%; border-collapse: collapse; } td, th { border: 0.3mm solid #555; padding: 1.6mm; vertical-align: top; }
th { background: #eee; text-align: left; font-size: 9.5pt; } td.w { height: 19mm; } small { font-size: 8.5pt; }
.ask { color: #666; font-style: italic; }
.q { break-inside: avoid; margin: 2mm 0 1mm; font-weight: 600; }
.lines { height: 16mm; background: repeating-linear-gradient(transparent 0 7.6mm, #bbb 7.6mm 7.9mm); }
.back { break-before: page; } .foot { color: #666; font-size: 8.5pt; margin-top: 4mm; }
"""


def _md(text: str) -> str:
    """Escape, then keep the chapter's **bold**, *italic* and `code`."""
    text = re.sub(r"\\(?:text|mathrm)\{([^}]*)\}", r"\1", strip_md(text))   # no maths typesetting on paper:
    text = html.escape(re.sub(r"\$([^$]+)\$", r"\1", text))                 # $J(q)$ prints as J(q)
    text = re.sub(r"\*\*(.+?)\*\*", r"<b>\1</b>", text)
    text = re.sub(r"(?<![\w*])\*(?!\s)(.+?)(?<!\s)\*(?![\w*])", r"<i>\1</i>", text)
    return re.sub(r"`([^`]+)`", r"<code>\1</code>", text)


def has_checks(nn: str) -> bool:
    """Whether `python -m exercises check NN` exists: chapter 12, a reading chapter, has no exercise file."""
    return any((DOCS.parent / "exercises").glob(f"ch{nn}_*.py"))


def _no_install(nn: str) -> str:
    """Where this chapter's notebook runs without an install: the browser beta (no account) where it can, else Colab."""
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import build_lite

    if any(nb.startswith(nn) for nb in build_lite.IN_BROWSER):
        return "<p>No install? Use the chapter's \u201cRun in your browser\u201d badge (no account) or Colab.</p>"
    if any(nb.startswith(nn) for nb in build_lite.NEEDS_INSTALL):
        return "<p>No install? Use the chapter's \u201cOpen in Colab\u201d badge (a Google account).</p>"
    return ""


def handout(path: Path) -> str:
    ch, e = chapter(path), html.escape
    nn = ch["nn"]
    out = [
        f"<!doctype html><html lang=en><meta charset=utf-8><title>Lab {nn}: {e(ch['title'])}</title>"
        f"<style>{CSS}</style>",
        f"<h1>Lab {nn} · {e(ch['title'])}</h1>",
        f"<div class=meta>Name: ____________________ &nbsp; Date: __________ &nbsp; {_md(ch['time'])}</div>",
        "<h2>By the end of this lab you can</h2><ul class=goals>"
        + "".join(f"<li>{_md(g)}</li>" for g in ch["goals"]) + "</ul>",
        "<h2>Before you start (2 minutes)</h2><pre>python -m exercises list          # the course is installed"
        + (f"\npython -m exercises check {nn}      # shows checks waiting: that's expected" if has_checks(nn) else "")
        + (f"\n{e(ch['run'])}" if ch["run"] else "") + "</pre>" + _no_install(nn),
        "<h2>Predict, then run</h2><p>For each experiment, write your prediction <b>before</b> you run the cell. "
        "A wrong prediction you can explain is worth more than a right guess.</p>",
        "<table><tr><th style='width:34%'>Experiment: what to change</th><th style='width:36%'>My prediction "
        "(before)</th><th>What I saw (after)</th></tr>",
    ]
    out += [f"<tr><td><b>{_md(x['name'])}</b><br><small>{_md(x['change'])}</small></td>"
            f"<td class=w><small class=ask>{_md(x['predict'])}</small></td><td class=w></td></tr>"
            for x in ch["experiments"]]
    out += ["</table>", "<h2>One thing that surprised me, and why</h2><div class=lines></div>",
            "<div class=back><h2>Check your understanding</h2><p>Answer from memory first. Then check the chapter.</p>"]
    out += [f"<div class=q>{i}. {_md(q)}</div><div class=lines></div>" for i, (q, _) in enumerate(ch["quiz"], 1)]
    out += ["<h2>Exercises</h2><ol>" + "".join(f"<li>{e(x)}</li>" for x in ch["exercises"]) + "</ol>",
            (f"<p>Check your code with <code>python -m exercises check {nn}</code>: you're done when it prints "
             "<b>✓ All … checks pass</b>.</p>" if has_checks(nn) else "<p>These have no auto-check: compare answers.</p>"),
            f"<div class=foot>Arm Planning Is Not Magic · chapter {nn} · generated from docs/{e(ch['file'])} · "
            "free to copy for teaching (MIT); please keep this line</div></div>"]
    return "\n".join(out) + "\n"


def print_pdf(pages: list) -> None:
    """(html path, pdf path) pairs, printed by Playwright's Chromium."""
    from playwright.sync_api import sync_playwright

    with sync_playwright() as pw:
        browser = pw.chromium.launch()
        page = browser.new_page()
        for src, pdf in pages:
            page.goto(src.resolve().as_uri())
            page.pdf(path=str(pdf), format="A4", print_background=True, prefer_css_page_size=True)
        browser.close()


def write_handouts(folder: Path, pdf: bool = True) -> list:
    """Every numbered chapter's handout into ``folder``: lab<NN>.html, and lab<NN>.pdf if ``pdf``. Returns the files,
    in chapter order (the PDFs when printed). The release attaches the PDFs (tools/release_assets.py)."""
    folder.mkdir(parents=True, exist_ok=True)
    pages = [(folder / f"lab{CHAPTER.match(page.name).group(1)}.html", page) for page in chapters()]
    for out, page in pages:
        out.write_text(handout(page), encoding="utf-8")
    if not pdf:
        return [out for out, _ in pages]
    print_pdf([(out, out.with_suffix(".pdf")) for out, _ in pages])
    return [out.with_suffix(".pdf") for out, _ in pages]


# --- command line ---------------------------------------------------------------------------------------------------

def chapters() -> list:
    return sorted(p for p in DOCS.glob("*.md") if CHAPTER.fullmatch(p.name) and p.name[:2] != "00")


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    sub = parser.add_subparsers(dest="what", required=True)
    d = sub.add_parser("deck", help="draft a Marp slide deck")
    d.add_argument("chapter", type=Path)
    d.add_argument("-o", "--out", type=Path, help="default: print it")
    d.add_argument("--assets", help="the docs folder, relative to the deck (for figures); default: found from -o")
    d.add_argument("--widgets", default=WIDGETS, help="the widgets bundle URL ('' for none)")
    h = sub.add_parser("handout", help="a printable lab handout (HTML, optionally PDF)")
    h.add_argument("chapter", type=Path, nargs="?")
    h.add_argument("-o", "--out", type=Path, required=True, help="an .html file, or a folder with --all")
    h.add_argument("--all", action="store_true", help="every numbered chapter")
    h.add_argument("--pdf", nargs="?", const=True, help="also print a PDF (a path, or next to the HTML)")
    args = parser.parse_args(argv)

    if args.what == "deck":
        text = deck(args.chapter, args.assets if args.assets is not None else assets_for(args.out), args.widgets)
        if args.out:
            args.out.parent.mkdir(parents=True, exist_ok=True)
            args.out.write_text(text, encoding="utf-8")
        else:
            sys.stdout.write(text)
        return 0

    if args.all:
        written = write_handouts(args.out, pdf=bool(args.pdf))
        print("\n".join(map(str, written)))
        return 0
    if not args.chapter:
        parser.error("which chapter? (or --all)")
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(handout(args.chapter), encoding="utf-8")
    print(args.out)
    if args.pdf:
        print_pdf([(args.out, args.out.with_suffix(".pdf") if args.pdf is True else Path(args.pdf))])
    return 0


if __name__ == "__main__":
    sys.exit(main())
