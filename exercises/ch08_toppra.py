"""Chapter 08 — TOPP-RA: how fast can the arm go around a bend?

Moving along a curve at path speed s_dot, each joint accelerates by q''(s) * s_dot**2 even at
constant speed (docs/08_toppra.md, section 2). On a circle of radius R in joint space that
"centripetal" term is s_dot**2 / R, so the acceleration limit caps the speed at sqrt(a_max * R).
The velocity limit caps it at v_max too. TOPP-RA's slowest point on the circle is exactly where
the tighter of the two caps bites.

(Both limits are per joint. On a circle the worst moment for each joint is when the motion lines
up with its axis, so the per-joint caps above are the binding ones.)

Run the checks with:  python -m exercises check 08
"""


def slowest_speed_on_circle(radius, v_max, a_max) -> float:
    """Path speed (rad/s) TOPP-RA can hold all the way round a joint-space circle of this radius.

    Hint: take the smaller of the velocity cap and the curvature cap sqrt(a_max * radius).
    """
    raise NotImplementedError("TODO: implement slowest_speed_on_circle()")
