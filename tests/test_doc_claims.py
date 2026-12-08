"""Claims in the chapters that a careful reader checked against their sources. Each test pins the corrected wording,
so the overstated version can't come back; where a claim can be computed, the test computes it."""

import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
DOCS = ROOT / "docs"


def doc(name: str) -> str:
    return (DOCS / name).read_text(encoding="utf-8")


def flat(text: str) -> str:
    """Text with line breaks folded to spaces, so a phrase can be found across a wrapped line."""
    return re.sub(r"\s+", " ", text)


# --- #148: TOPP-RA's optimality holds under Pham & Pham's conditions (Theorems 2 and 3) ------------------------------

def test_toppra_optimality_is_stated_with_the_theorems_conditions():
    section = flat(doc("08_toppra.md").split("## 10. What TOPP-RA Guarantees")[1].split("\n## ")[0])
    assert "On a fine enough grid, and if the path has no **zero-inertia point**" in section
    assert "Theorem 2" in section and "within O(Δ) of that optimum" in section and "Theorem 3" in section
    assert "TOPP-RA produces the time-optimal timing **on its grid**" not in flat(doc("08_toppra.md"))
    glossary = doc("glossary.md")
    assert re.search(r"^\| \*\*Zero-inertia point\*\* \|.*\| \[08 TOPP-RA\]\(08_toppra\.md\) \|$", glossary, re.M)
