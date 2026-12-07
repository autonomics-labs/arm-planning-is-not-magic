"""Checks for exercises/ch09_ruckig_vs_toppra.py"""

import pytest

from exercises import load

ex = load("09")


def test_trapezoid_case():
    # a_max**2 / j_max = 0.8 < 1, so acceleration saturates: 1/2 + 2/5 = 0.9 s.
    assert ex.jerk_limited_ramp_time(1.0, a_max=2.0, j_max=5.0) == pytest.approx(0.9), \
        "There is time to reach a_max: t = v_target / a_max + a_max / j_max = 0.5 + 0.4."


def test_triangle_case():
    # 0.5 < a_max**2 / j_max = 0.8: never reaches a_max. t = 2 * sqrt(0.5 / 5).
    assert ex.jerk_limited_ramp_time(0.5, a_max=2.0, j_max=5.0) == pytest.approx(2 * (0.1**0.5)), \
        "Too little speed to gain to reach a_max: the acceleration profile is a triangle."


def test_infinite_jerk_is_topp_ra():
    assert ex.jerk_limited_ramp_time(1.0, a_max=2.0, j_max=1e12) == pytest.approx(0.5), \
        "With unlimited jerk you just hold a_max: v_target / a_max, exactly what TOPP-RA does."


@pytest.mark.parametrize("v_target, a_max, j_max", [(1.0, 2.0, 5.0), (0.5, 2.0, 5.0), (2.0, 1.0, 10.0)])
def test_matches_ruckig(v_target, a_max, j_max):
    ruckig = pytest.importorskip("ruckig")
    otg, inp, traj = ruckig.Ruckig(1), ruckig.InputParameter(1), ruckig.Trajectory(1)
    inp.control_interface = ruckig.ControlInterface.Velocity
    inp.current_position, inp.current_velocity, inp.current_acceleration = [0.0], [0.0], [0.0]
    inp.target_velocity, inp.target_acceleration = [v_target], [0.0]
    inp.max_velocity, inp.max_acceleration, inp.max_jerk = [1e3], [a_max], [j_max]
    otg.calculate(inp, traj)
    assert ex.jerk_limited_ramp_time(v_target, a_max, j_max) == pytest.approx(traj.duration, rel=1e-3), \
        f"Ruckig needs {traj.duration:.4f} s for this ramp; your formula should agree."
