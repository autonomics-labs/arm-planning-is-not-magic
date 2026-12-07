"""Chapter 09 — Ruckig vs TOPP-RA: what a jerk limit costs.

TOPP-RA switches acceleration instantly (infinite jerk). Ruckig ramps it at most j_max per second.
Take one joint from rest to a target speed v_target, ending with zero acceleration:

  * If there is time to reach a_max: ramp up a_max/j_max seconds, hold a_max, ramp down a_max/j_max.
  * If not (v_target < a_max**2 / j_max): ramp up, then immediately ramp down. The acceleration
    profile is a triangle that peaks below a_max.

Run the checks with:  python -m exercises check 09
"""


def jerk_limited_ramp_time(v_target, a_max, j_max) -> float:
    """Minimum time (s) to go from rest to v_target (rad/s) with |acc| <= a_max and |jerk| <= j_max.

    Hint (trapezoid case): with infinite jerk the answer is v_target / a_max. Each ramp spends
    a_max / j_max seconds at only half of a_max on average, so the ramps add a delay. How much?
    Hint (triangle case): the acceleration peaks at a_p = sqrt(v_target * j_max).
    """
    raise NotImplementedError("TODO: implement jerk_limited_ramp_time()")
