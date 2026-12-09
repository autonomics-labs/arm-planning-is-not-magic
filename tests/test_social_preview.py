"""docs/assets/social-preview.png is frozen: GitHub shows the copy uploaded by hand in Settings -> Social preview (there
is no API), so the file in the repo must not drift from it.

If you changed it on purpose (`python tools/capture_readme_media.py --social-preview`), update EXPECTED_SHA256 below
and re-upload the file in the repo's Settings -> Social preview.
"""

import ast
import hashlib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PREVIEW = ROOT / "docs" / "assets" / "social-preview.png"
TOOL = ROOT / "tools" / "capture_readme_media.py"

EXPECTED_SHA256 = "2a808eaf27c32ea507bf613d2ccd92ef1d391dee0540cfb9b081a926178e66a7"   # the 2.1.1 hero look


def test_the_social_preview_is_the_frozen_file():
    digest = hashlib.sha256(PREVIEW.read_bytes()).hexdigest()
    assert digest == EXPECTED_SHA256, (
        "docs/assets/social-preview.png changed. If that was on purpose, set EXPECTED_SHA256 to "
        f"{digest} and re-upload the file in Settings -> Social preview; otherwise restore it "
        "(git checkout -- docs/assets/social-preview.png).")


def test_only_the_opt_in_command_rewrites_it():
    """No media run (everything, or --only hero) redraws the preview: only rebuild_social_preview, behind
    --social-preview, calls capture_social, and it prints the re-upload reminder."""
    tree = ast.parse(TOOL.read_text(encoding="utf-8"))
    callers = {
        fn.name
        for fn in ast.walk(tree) if isinstance(fn, ast.FunctionDef)
        for call in ast.walk(fn)
        if isinstance(call, ast.Call) and getattr(call.func, "id", None) == "capture_social"
    }
    assert callers == {"rebuild_social_preview"}
    source = TOOL.read_text(encoding="utf-8")
    assert '"remember to re-upload in Settings -> Social preview"' in source
    assert 'choices=["hero", "planners", "terminal", "controller"]' in source   # no "social" in --only
