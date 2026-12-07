"""REFERENCE SOLUTION. Chapter 10 — Controllers and execution: making the motors follow the plan."""


def control_torque(q_ref, qd_ref, qdd_ref, q, qd, inertia, friction, kp, kd, feedforward=True):
    """Return the motor torque for one joint (or arrays of joints, element-wise)."""
    torque = kp * (q_ref - q) + kd * (qd_ref - qd)
    if feedforward:
        torque = torque + inertia * qdd_ref + friction * qd_ref
    return torque


def delay_error(peak_velocity, latency):
    """Predict the tracking error (rad) caused by commands arriving `latency` seconds late."""
    return peak_velocity * latency
