"""Tests for tools/traffic_archive.py (docs-platform E5)."""

import importlib.util
from pathlib import Path

_spec = importlib.util.spec_from_file_location(
    "traffic_archive",
    Path(__file__).resolve().parents[1] / "tools" / "traffic_archive.py",
)
traffic = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(traffic)


def test_traffic_archive_keeps_one_row_per_day_and_one_snapshot_per_run(tmp_path):
    def fetch(day_counts):
        def api(path):
            if path in ("views", "clones"):
                rows = [{"timestamp": f"{d}T00:00:00Z", "count": c, "uniques": c // 2} for d, c in day_counts]
                return {path: rows}
            return [{"path": "/x", "count": 1, "uniques": 1}]
        return api

    traffic.update(tmp_path, fetch([("2026-12-01", 4), ("2026-12-02", 6)]), today="2026-12-02")
    written = traffic.update(tmp_path, fetch([("2026-12-02", 9), ("2026-12-03", 2)]), today="2026-12-03")
    assert written["views.json"] == {
        "2026-12-01": {"count": 4, "uniques": 2},
        "2026-12-02": {"count": 9, "uniques": 4},
        "2026-12-03": {"count": 2, "uniques": 1},
    }  # the partial day is overwritten
    assert sorted(written["paths.json"]) == ["2026-12-02", "2026-12-03"]
