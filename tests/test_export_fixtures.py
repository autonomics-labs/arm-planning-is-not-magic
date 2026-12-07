"""Tests for tools/export_fixtures.py and web/fixtures/*.json."""

import json
import shutil
import subprocess

import numpy as np
import pytest

import core.path_smoothing as path_smoothing
import planners.scratch as scratch
from tools.export_fixtures import (
    DEFAULT_OUT_DIR,
    FIXTURES,
    Mulberry32,
    Planar2LinkRobot,
    check_all,
    export_all,
    main,
)


def test_committed_fixtures_are_up_to_date():
    assert check_all(DEFAULT_OUT_DIR) == []
    assert main(["--check", "--out-dir", str(DEFAULT_OUT_DIR)]) == 0


def test_check_detects_missing_and_stale_fixtures(tmp_path):
    assert main(["--check", "--out-dir", str(tmp_path)]) == 1
    export_all(tmp_path)
    assert main(["--check", "--out-dir", str(tmp_path)]) == 0

    first_file = tmp_path / FIXTURES[0][0]
    first_file.write_text('{"tampered": true}\n', encoding="utf-8")
    (problem,) = check_all(tmp_path)
    assert problem.startswith(f"stale: {first_file} (")
    assert main(["--check", "--out-dir", str(tmp_path)]) == 1


def test_check_tolerates_float_noise_but_not_real_changes():
    """Cross-platform float noise passes; structure, ints, bools, strings and PRNG draws stay exact."""
    from tools.export_fixtures import first_difference

    base = {"name": "a", "ok": True, "count": 3, "xs": [0.1, 2.5e-3, -7.0]}
    noisy = {"name": "a", "ok": True, "count": 3, "xs": [0.1 + 3.6e-15, 2.5e-3, -7.0 - 8.9e-16]}
    assert first_difference(base, noisy) is None                        # measured Linux noise
    assert first_difference(base, {**base, "xs": [0.1, 2.5e-3 + 1e-6, -7.0]}) is not None
    assert first_difference(base, {**base, "count": 4}) is not None      # ints exact
    assert first_difference(base, {**base, "count": 3.0}) is not None    # types exact
    assert first_difference(base, {**base, "ok": 1}) is not None         # bool is not int
    assert first_difference(base, {**base, "name": "b"}) is not None
    assert first_difference(base, {**base, "xs": [0.1, 2.5e-3]}) is not None
    assert first_difference(base, {k: v for k, v in base.items() if k != "ok"}) is not None
    assert first_difference({"x": 0.1}, {"x": 0.1 + 1e-17}) is None
    assert first_difference({"x": 0.5}, {"x": 0.5 + 2**-53}, exact=True) is not None   # PRNG


def test_export_restores_scratch_default_rng():
    before = scratch.np.random.default_rng
    before_randint = path_smoothing.np.random.randint
    main(["--check", "--out-dir", str(DEFAULT_OUT_DIR)])
    assert scratch.np.random.default_rng is before
    assert path_smoothing.np.random.randint is before_randint


def test_mulberry32_matches_javascript_math_imul_bit_for_bit():
    prng_data = json.loads((DEFAULT_OUT_DIR / "prng.json").read_text(encoding="utf-8"))
    for seq in prng_data["sequences"]:
        assert len(seq["uint32"]) == 16
        assert len(seq["float64"]) == 16
        assert all(0 <= u < 2**32 for u in seq["uint32"])
        assert all(0.0 <= f < 1.0 for f in seq["float64"])

    node = shutil.which("node")
    if node is None:
        pytest.skip("Node.js not installed for JS cross-check")

    js_code = """
    const fs = require("fs");
    const fixture = JSON.parse(fs.readFileSync(process.argv[1], "utf8"));
    function mulberry32(seed) {
      let state = seed >>> 0;
      return () => {
        state = (state + 0x6d2b79f5) >>> 0;
        let t = Math.imul(state ^ (state >>> 15), 1 | state);
        t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
        const u = (t ^ (t >>> 14)) >>> 0;
        return [u, u / 4294967296];
      };
    }
    for (const seq of fixture.sequences) {
      const next = mulberry32(seq.seed);
      for (let i = 0; i < seq.uint32.length; i++) {
        const [u, f] = next();
        if (u !== seq.uint32[i] || f !== seq.float64[i]) {
          throw new Error(`Mismatch seed=${seq.seed} i=${i}: ${u} vs ${seq.uint32[i]}`);
        }
      }
    }
    const uNext = mulberry32(fixture.uniform_2d_pi.seed);
    const [lo, hi] = [fixture.uniform_2d_pi.lower, fixture.uniform_2d_pi.upper];
    for (const sample of fixture.uniform_2d_pi.samples) {
      for (let d = 0; d < 2; d++) {
        const val = lo[d] + (hi[d] - lo[d]) * uNext()[1];
        if (val !== sample[d]) {
          throw new Error(`Uniform mismatch: ${val} vs ${sample[d]}`);
        }
      }
    }
    """
    subprocess.run(
        [node, "-e", js_code, str(DEFAULT_OUT_DIR / "prng.json")],
        check=True,
    )


def test_mulberry32_uniform_handles_2d_bounds():
    rng = Mulberry32(42)
    sample = rng.uniform([-1.0, 2.0], [1.0, 4.0])
    assert sample.shape == (2,)
    assert -1.0 <= sample[0] < 1.0
    assert 2.0 <= sample[1] < 4.0


def test_kinematics_grid_links_are_superset_of_tip_only():
    data = json.loads((DEFAULT_OUT_DIR / "kinematics_2link.json").read_text(encoding="utf-8"))
    assert len(data["fk_samples"]) == 20
    assert len(data["cspace_grids"]) == 3
    for grid in data["cspace_grids"]:
        link = np.asarray(grid["link_collision"], dtype=bool)
        tip = np.asarray(grid["tip_only_collision"], dtype=bool)
        assert link.shape == (grid["grid_size"], grid["grid_size"])
        assert np.all(link[tip])
        assert np.count_nonzero(link & ~tip) > 0


def test_collision_fixture_cases_are_consistent():
    data = json.loads((DEFAULT_OUT_DIR / "collision.json").read_text(encoding="utf-8"))
    for key in ("segment_circle_2d", "arm_circle_2d", "segment_segment_3d", "shape_segment_3d"):
        assert len(data[key]) >= 6
    for case in data["segment_circle_2d"]:
        assert case["collides"] == (case["distance"] <= case["radius"])
    for case in data["shape_segment_3d"]:
        assert case["collides"] == (case["distance"] <= case["capsule_radius"])


def test_planner_traces_cover_all_algorithms_rewire_and_break_it():
    data = json.loads((DEFAULT_OUT_DIR / "planners_2link.json").read_text(encoding="utf-8"))
    traces = {t["name"]: t for t in data["traces"]}
    for scene in ("single_disk", "narrow_passage"):
        for suffix in ("rrt_seed1", "rrt_connect_seed1", "rrt_star_seed1", "prm_seed1"):
            trace = traces[f"{scene}_{suffix}"]
            assert trace["found"] is True
            assert len(trace["path"]) >= 2
            np.testing.assert_allclose(trace["path"][0], trace["q_start"])
            np.testing.assert_allclose(trace["path"][-1], trace["q_goal"])
            robot = Planar2LinkRobot(data["scenes"][scene]["obstacles"])
            assert all(not robot.in_collision(q) for q in trace["path"])

    assert any(ev["kind"] == "rewire" for ev in traces["single_disk_rrt_star_seed1"]["events"])
    assert traces["break_it_goal_bias_1"]["found"] is False


def test_toppra_fixture_cases_match_limits_and_reach_targets():
    data = json.loads((DEFAULT_OUT_DIR / "toppra.json").read_text(encoding="utf-8"))
    assert data["path"]["grid"]["intervals"] == 200
    assert len(data["topp_cases"]) == 3
    for case in data["topp_cases"]:
        n = len(case["sd"])
        assert n == 201
        assert len(case["x_mvc"]) == n
        assert len(case["x_controllable_max"]) == n
        assert case["duration"] > 0.0
        sd_sq = np.square(case["sd"])
        assert np.all(sd_sq <= np.asarray(case["x_mvc"]) + 1e-6)
        assert np.all(sd_sq <= np.asarray(case["x_controllable_max"]) + 1e-6)

    assert len(data["scurve_cases"]) == 5
    for case in data["scurve_cases"]:
        samples = case["samples"]
        assert len(samples) == 41
        assert np.isclose(samples[0]["p"], 0.0, atol=1e-9)
        assert np.isclose(samples[-1]["p"], case["distance"], atol=1e-9)
        assert np.isclose(samples[-1]["t"], case["duration"], atol=1e-9)


def test_edge_tunnel_and_ur5_ik_fixtures():
    edge_data = json.loads((DEFAULT_OUT_DIR / "edge_tunnel.json").read_text(encoding="utf-8"))
    assert len(edge_data["cases"]) == 9
    coarse = [c for c in edge_data["cases"] if c["edge_step"] == 0.5 and len(c["obstacles"]) == 1]
    assert any(c["discrete_valid"] is True and c["obstacles"][0]["cx"] > 0 for c in coarse)
    fine_seq = next(
        c for c in edge_data["cases"] if c["edge_step"] == 0.1 and c["order"] == "sequential"
    )
    fine_bis = next(
        c for c in edge_data["cases"] if c["edge_step"] == 0.1 and c["order"] == "bisection"
    )
    assert fine_seq["discrete_valid"] is False
    assert fine_bis["discrete_valid"] is False
    assert fine_bis["checks_used"] < fine_seq["checks_used"]

    ik_data = json.loads((DEFAULT_OUT_DIR / "ur5_ik.json").read_text(encoding="utf-8"))
    assert len(ik_data["joint_names"]) == 6
    by_name = {t["name"]: t for t in ik_data["targets"]}
    assert len(by_name["chapter03"]["solutions"]) == 8
    assert len(by_name["wrist_singular"]["solutions"]) == 6
    assert len(by_name["behind"]["solutions"]) == 8
    assert all(t["max_fk_error"] < 1e-12 for t in ik_data["targets"])


def test_smoothing_fixture_covers_fallback_quadratic_and_linear():
    data = json.loads((DEFAULT_OUT_DIR / "smoothing.json").read_text(encoding="utf-8"))
    assert len(data["cases"]) == 12
    by_name = {c["name"]: c for c in data["cases"]}
    assert by_name["ch06_two_disks_quadratic_3wp"]["shortcut_waypoints"] == 3
    assert by_name["direct_2wp_linear"]["raw_waypoints"] == 2
    assert by_name["direct_2wp_linear"]["final_points"] == 100
    assert any(c["used_fallback"] for c in data["cases"])
    for case in data["cases"]:
        assert case["shortcut_length"] <= case["raw_length"] + 1e-9
        assert case["collision_checks"]["total"] >= case["collision_checks"]["spline_validation"]
