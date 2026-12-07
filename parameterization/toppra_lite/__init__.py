"""toppra-lite: a small pure-NumPy/SciPy port of TOPP-RA, so the course can time paths where the real ``toppra``
package can't be installed (in the browser, under Pyodide).

**A teaching port, not a replacement.** It covers only what this course uses: joint velocity and acceleration
limits, a cubic-spline path, and timing from rest to rest. It follows the same algorithm as
``web/src/core/toppra.ts`` (Pham & Pham 2018): on a grid of the path parameter s, with x = ṡ² and u = s̈, every
limit is linear in u for a given x, so each step is a one-variable linear program with a closed-form answer.

``parameterization.toppra_parameterization`` uses it only when ``import toppra`` fails, and says so once.
``tests/test_toppra_lite.py`` checks it against the real toppra: the golden fixture ``web/fixtures/toppra.json``
and live comparisons on random paths.
"""
from scipy.interpolate import CubicSpline

from . import algorithm, constraint  # noqa: F401


class SplineInterpolator:
    """Same as toppra's: a not-a-knot cubic spline q(s) through the waypoints."""

    def __init__(self, ss_waypoints, waypoints, bc_type="not-a-knot"):
        self.cspl = CubicSpline(ss_waypoints, waypoints, bc_type=bc_type)
        self.ss_waypoints = ss_waypoints
        self.path_interval = (float(ss_waypoints[0]), float(ss_waypoints[-1]))
        self.dof = 1 if self.cspl.c.ndim == 2 else self.cspl.c.shape[-1]

    def __call__(self, s, order=0):
        return self.cspl(s, order) if order else self.cspl(s)
