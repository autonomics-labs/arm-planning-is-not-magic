"""tools/fit_capsules.py: one capsule-fitting method (#86's) for every arm."""

import numpy as np
import pytest

from core.robot_model import ROBOTS, robot_model
from tools import fit_capsules

E_SERIES = [name for name in ROBOTS if name != "ur5"]


@pytest.mark.parametrize("name", E_SERIES)
def test_fit_reproduces_the_committed_capsules(name):
    """The e-series' collision blocks are this tool's output, so refitting changes nothing."""
    robot = robot_model(name)
    _, _, radii, housings = fit_capsules.fit(ROBOTS[name])
    np.testing.assert_allclose(radii, robot.link_radii, rtol=0, atol=1e-6)   # the URDF stores 6 decimals
    assert len(housings) == len(robot.housings[0])


@pytest.mark.parametrize("name", E_SERIES)
def test_write_is_a_no_op_on_the_committed_urdf(name):
    """--write regenerates the URDF's collision blocks byte for byte (the copy sits next to the meshes it refers to)."""
    copy = ROBOTS[name].parent / f"refit_{name}_copy.urdf"
    try:
        copy.write_text(ROBOTS[name].read_text())
        fit_capsules.main([str(copy), "--write"])
        assert copy.read_text() == ROBOTS[name].read_text()
    finally:
        copy.unlink(missing_ok=True)


def test_write_refuses_the_ur5():
    with pytest.raises(SystemExit):
        fit_capsules.main([str(ROBOTS["ur5"]), "--write"])


def test_given_the_ur5s_chain_radii_it_finds_86s_housings():
    """#86 kept the UR5's chain radii and fitted joint housings with this search (on sampled surface points with a
    0.5 mm tolerance, then rounded some radii up by hand). Given the same radii, the tool finds the same six housings:
    same links, same joints, parallel axes, radii within 3 mm. What differs is how long each one is."""
    robot = robot_model("ur5")
    frames, P, radii, housings = fit_capsules.fit(ROBOTS["ur5"], chain_radii=robot.link_radii)
    np.testing.assert_array_equal(radii, robot.link_radii)               # step 2 never fires on the UR5
    starts, ends = robot.capsule_segments(np.zeros(6))
    links, shipped_radii = robot.housings
    shipped = [(link, starts[8 + h], ends[8 + h], shipped_radii[h]) for h, link in enumerate(links)]
    assert sorted(h[0] for h in housings) == sorted(h[0] for h in shipped)

    def joint(a, b):
        return int(np.linalg.norm(P - (a + b) / 2, axis=1).argmin())

    unmatched = list(shipped)
    for link, a, b, r in housings:
        match = next(s for s in unmatched if s[0] == link and joint(s[1], s[2]) == joint(a, b))
        unmatched.remove(match)
        u, v = (b - a) / np.linalg.norm(b - a), (match[2] - match[1]) / np.linalg.norm(match[2] - match[1])
        assert abs(u @ v) > 0.99, f"housing on link {link}: axis differs from #86's"
        assert abs(r - match[3]) <= 0.003 + 1e-9, f"housing on link {link}: {r * 1000:.0f} mm vs #86's {match[3] * 1000:.0f} mm"
    assert not unmatched
