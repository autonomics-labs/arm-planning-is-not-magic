"""REFERENCE SOLUTION. Chapter 08 — TOPP-RA: how fast can the arm go around a bend?"""


def slowest_speed_on_circle(radius, v_max, a_max) -> float:
    """Path speed (rad/s) TOPP-RA can hold all the way round a joint-space circle of this radius."""
    return min(v_max, (a_max * radius) ** 0.5)
