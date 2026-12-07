"""Chapter 07 — Path vs trajectory: the fastest rest-to-rest move along a straight line.

To cover `distance` starting and ending at rest, with |velocity| <= v_max and
|acceleration| <= a_max, the fastest motion is "bang-coast-bang":
accelerate at a_max, cruise at v_max, decelerate at a_max.
If the distance is too short to ever reach v_max, there is no cruise phase
and the velocity profile is a triangle instead of a trapezoid.
This is exactly what TOPP-RA computes for a straight path (docs/07, docs/08).

Run the checks with:  python -m exercises check 07
"""


def rest_to_rest_duration(distance, v_max, a_max) -> float:
    """Minimum time (s) to move `distance` (rad) from rest to rest under v_max and a_max.

    Hint: accelerating from 0 to v_max takes v_max / a_max seconds and covers
    v_max**2 / (2 * a_max). Compare twice that with `distance` to decide between the
    triangle and the trapezoid case.
    """
    raise NotImplementedError("TODO: implement rest_to_rest_duration()")
