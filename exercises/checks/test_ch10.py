"""Checks for exercises/ch10_controllers_and_execution.py"""

import numpy as np
import pytest

from exercises import load

ex = load("10")

J, B = 1.0, 0.5                      # the controller's model of the motor
OMEGA = 20.0                         # feedback bandwidth [rad/s], as in demo 10
KP, KD = J * OMEGA**2, J * 2 * OMEGA


def test_on_the_plan_only_feedforward_acts():
    torque = ex.control_torque(1.0, 0.5, 2.0, q=1.0, qd=0.5, inertia=J, friction=B, kp=KP, kd=KD)
    assert torque == pytest.approx(J * 2.0 + B * 0.5), \
        "With zero error, feedback is zero: torque = inertia * qdd_ref + friction * qd_ref."


def test_feedback_pushes_toward_the_reference():
    torque = ex.control_torque(1.0, 0.0, 0.0, q=0.9, qd=0.0, inertia=J, friction=B, kp=KP, kd=KD)
    assert torque == pytest.approx(KP * 0.1), "0.1 rad behind the reference: torque = kp * (q_ref - q) > 0."
    torque = ex.control_torque(0.0, 0.0, 0.0, q=0.0, qd=0.2, inertia=J, friction=B, kp=KP, kd=KD)
    assert torque == pytest.approx(-KD * 0.2), "Moving at 0.2 rad/s when you should be still: brake with kd."


def test_feedforward_can_be_switched_off():
    torque = ex.control_torque(1.0, 0.5, 2.0, q=1.0, qd=0.5, inertia=J, friction=B, kp=KP, kd=KD,
                               feedforward=False)
    assert torque == pytest.approx(0.0), "Feedback only, and no error: no torque at all."


def test_works_on_arrays_of_joints():
    q_ref = np.array([0.1, 0.2])
    torque = ex.control_torque(q_ref, np.zeros(2), np.zeros(2), np.zeros(2), np.zeros(2), J, B, KP, KD)
    np.testing.assert_allclose(torque, KP * q_ref, err_msg="Use element-wise arithmetic (numpy arrays).")


def _track(feedforward, true_inertia=1.1):
    """Simulate one joint (10 % heavier than modelled) following 0.5*sin(2t) at 1 kHz; return max error."""
    dt, q, qd, worst = 1e-3, 0.0, 1.0, 0.0
    for k in range(3000):
        t = k * dt
        q_ref, qd_ref, qdd_ref = 0.5 * np.sin(2 * t), np.cos(2 * t), -2 * np.sin(2 * t)
        worst = max(worst, abs(q_ref - q))
        torque = ex.control_torque(q_ref, qd_ref, qdd_ref, q, qd, J, B, KP, KD, feedforward=feedforward)
        qd += (torque - B * qd) / true_inertia * dt
        q += qd * dt
    return worst


def test_feedforward_makes_tracking_much_better():
    with_ff, without_ff = _track(True), _track(False)
    assert with_ff < 0.2 * without_ff, (
        f"Max error {with_ff:.4f} rad with feedforward vs {without_ff:.4f} without: feedforward should do "
        "most of the work, leaving feedback only the 10 % model error."
    )


def test_delay_error_is_velocity_times_latency():
    assert ex.delay_error(2.0, 0.03) == pytest.approx(0.06), "2 rad/s for 30 ms covers 0.06 rad."


def test_delay_error_matches_a_late_trapezoid_motion():
    # A rest-to-rest move that cruises at 1.5 rad/s; follow it perfectly, but 40 ms late.
    t = np.linspace(0, 3, 30001)
    v, a = 1.5, 3.0
    ramp = v / a
    vel = np.clip(np.minimum(a * t, a * (3 - t)), 0, v)
    q = np.concatenate([[0], np.cumsum((vel[1:] + vel[:-1]) / 2 * np.diff(t))])
    lag = q - np.interp(t - 0.04, t, q)
    assert ex.delay_error(v, 0.04) == pytest.approx(lag.max(), rel=0.02), (
        f"Following 40 ms late lags the plan by up to {lag.max():.4f} rad at {v} rad/s "
        f"(ramp time {ramp:.1f} s). Your prediction should match."
    )
