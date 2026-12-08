"""Chapter 10's box on what its controller simulation leaves out: its numbers, recomputed from the UR5's URDF masses
and the demo's own gains, so the chapter can't drift from them."""

import importlib.util
import re
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
DISTAL = ("upper_arm_link", "forearm_link", "wrist_1_link", "wrist_2_link", "wrist_3_link")


def _demo():
    spec = importlib.util.spec_from_file_location("demo10", ROOT / "demos" / "10_tracking_controller.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _arm(q):
    """(gravity torque at the shoulder [N m], shoulder and base inertia [kg m^2]) at `q`. Each link's inertia about an
    axis is its own inertia tensor, rotated into the world, plus its mass at its centre (parallel-axis theorem)."""
    yourdfpy = pytest.importorskip("yourdfpy")
    urdf = yourdfpy.URDF.load(str(ROOT / "robots" / "ur5" / "ur5.urdf"))
    urdf.update_cfg(np.asarray(q, dtype=float))
    joints = {j.name: j for j in urdf.robot.joints}

    def axis(name):
        T = urdf.get_transform(joints[name].child)
        return T[:3, 3], T[:3, :3] @ np.asarray(joints[name].axis, dtype=float)

    (p_lift, a_lift), (p_base, a_base) = axis("shoulder_lift_joint"), axis("shoulder_pan_joint")
    torque = lift = base = 0.0
    for link in urdf.robot.links:
        if link.name not in DISTAL + ("shoulder_link",):
            continue
        origin = link.inertial.origin if link.inertial.origin is not None else np.eye(4)
        frame, m = urdf.get_transform(link.name) @ origin, link.inertial.mass
        c, own = frame[:3, 3], frame[:3, :3] @ np.asarray(link.inertial.inertia, dtype=float) @ frame[:3, :3].T

        def about(point, axis):
            r = c - point
            return m * np.sum((r - np.dot(r, axis) * axis) ** 2) + axis @ own @ axis

        if link.name in DISTAL:
            torque += np.dot(np.cross(c - p_lift, [0.0, 0.0, -9.81 * m]), a_lift)
            lift += about(p_lift, a_lift)
        base += about(p_base, a_base)
    return abs(torque), lift, base


def test_chapter_10_says_what_gravity_and_coupling_would_change_with_the_right_numbers():
    demo = _demo()
    stretched, folded = [0] * 6, [0, -1.57, 2.8, -1.2, 0, 0]
    first, second = (_arm(q)[0] for q in demo.WAYPOINTS[:2])        # the demo's own path, not a hand-typed pose
    (g_out, lift_out, base_out), (_, lift_in, base_in) = _arm(stretched), _arm(folded)
    kp = demo.INERTIA[1] / 1.1 * demo.OMEGA ** 2                  # the shoulder's gain with the default 10 % model error
    sags = [np.degrees(g / kp) for g in (first, second, g_out)]

    text = (ROOT / "docs" / "10_controllers_and_execution.md").read_text(encoding="utf-8")
    box = re.sub(r"\s*\n>\s*", " ", text[text.index("**What this simulation leaves out"):text.index("**Break it.**")])
    assert (f"about {first:.0f} N·m at this demo's first waypoint, {second:.0f} N·m at its second, and {g_out:.0f} N·m"
            in box)
    assert f"Kp ≈ {round(kp, -1):.0f} N·m/rad" in box
    assert f"about {sags[0]:.1f}–{sags[1]:.1f}° along this demo's path and {sags[2]:.1f}° stretched out" in box
    assert f"about {lift_out / lift_in:.0f}× larger stretched out than folded, and the base's about {base_out / base_in:.0f}×" in box
    # Where a learner meets the numbers: the box comes before the Break-its, and the widget's caption says it too.
    assert text.index("What this simulation leaves out") < text.index("**Break it.**")
    caption = text[text.index("<tracking-controller>"):]
    assert re.search(r"no gravity.*none of the coupling", caption.split("## Check yourself")[0], re.S)
