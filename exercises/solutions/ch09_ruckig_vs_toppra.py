"""REFERENCE SOLUTION. Chapter 09 — Ruckig vs TOPP-RA: what a jerk limit costs."""


def jerk_limited_ramp_time(v_target, a_max, j_max) -> float:
    """Minimum time (s) to go from rest to v_target (rad/s) with |acc| <= a_max and |jerk| <= j_max."""
    if v_target <= 0:
        return 0.0
    if v_target >= a_max**2 / j_max:
        # Trapezoid: two ramps of a_max/j_max s give a_max**2/j_max of speed; hold a_max for the rest.
        return v_target / a_max + a_max / j_max
    # Triangle: ramp up to a_p and straight back down, gaining a_p**2 / j_max = v_target.
    return 2.0 * (v_target / j_max) ** 0.5
