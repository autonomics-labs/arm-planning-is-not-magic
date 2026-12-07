"""Chapter 10 — Controllers and execution: making the motors follow the plan.

The plan says where each joint should be at every instant: q_ref(t), with velocity qd_ref and
acceleration qdd_ref. A joint motor obeys  J * qdd = torque - b * qd  (inertia J, friction b).
The classic controller (demos/10_tracking_controller.py) sends

    torque = J * qdd_ref + b * qd_ref          feedforward: what the plan says the motion needs
           + kp * (q_ref - q) + kd * (qd_ref - qd)   feedback: corrects whatever is left

Run the checks with:  python -m exercises check 10
"""


def control_torque(q_ref, qd_ref, qdd_ref, q, qd, inertia, friction, kp, kd, feedforward=True):
    """Return the motor torque for one joint (or arrays of joints, element-wise).

    Hint: feedback is kp * (position error) + kd * (velocity error), both "reference minus actual".
    Add the feedforward term only when `feedforward` is True.
    """
    raise NotImplementedError("TODO: implement control_torque()")


def delay_error(peak_velocity, latency):
    """Predict the tracking error (rad) caused by commands arriving `latency` seconds late.

    Even a perfect controller follows the *late* command, so while the joint moves at speed v it lags
    the plan by about the distance it covers in `latency` seconds. How big does that get at most?

    Hint: one line. To compare with `python demos/10_tracking_controller.py --latency 0.03` (2.64 deg on joint 1),
    use the speed the base joint actually reaches, 1.54 rad/s, not its 2 rad/s limit.
    """
    raise NotImplementedError("TODO: implement delay_error()")
