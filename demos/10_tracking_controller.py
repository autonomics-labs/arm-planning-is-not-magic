#!/usr/bin/env python3
"""
Demo 10: a controller tracking a planned trajectory (docs/10_controllers_and_execution.md).

Planning ends with a timed trajectory q_ref(t). Something still has to make the motors follow it. This demo
simulates the simplest honest version: each UR5 joint is a motor with inertia J and friction b,

    J * acceleration = torque - b * velocity,

driven at 1 kHz by the classic controller

    torque = feedforward               +  feedback
           = J*qdd_ref + b*qd_ref      +  Kp*(q_ref - q) + Kd*(qd_ref - qd)

Feedforward applies the torque the plan says the motion needs; feedback corrects whatever is left. The
controller's model of J is deliberately 10 % wrong (real robots never match their model), so the error is
small but not zero.

Break it (see the chapter):

    python demos/10_tracking_controller.py                      # baseline
    python demos/10_tracking_controller.py --no-feedforward     # feedback only
    python demos/10_tracking_controller.py --waypoint-dt 0.2    # controller gets a waypoint only every 200 ms
    python demos/10_tracking_controller.py --latency 0.03       # commands reach the motors 30 ms late
    python demos/10_tracking_controller.py --jerk-limit 10      # a jerk-limited (Ruckig) reference instead

TOPP-RA's trajectory is time-optimal, so its acceleration jumps: from 0 to the limit at the start, back to 0 at the
end, and between +a_max and -a_max at every switch (bang-bang, unbounded jerk; chapter 08). That is by design, not a
bug, and the feedforward torque jumps with it. --jerk-limit times the same waypoints with Ruckig instead (chapter
09), so you can measure what bounding jerk changes for this controller.
"""

import argparse
import os

import numpy as np

from parameterization.toppra_parameterization import ToppraTimeParameterizer

DT = 0.001                                                    # controller period: 1 kHz
INERTIA = np.array([2.0, 2.0, 1.0, 0.3, 0.3, 0.1])            # what the motors really are [kg m^2]
FRICTION = 0.5 * INERTIA                                      # viscous friction [N m s/rad]
OMEGA = 20.0                                                  # feedback bandwidth [rad/s]
DAMPING = 1.0                                                 # critically damped

# A fixed 3-waypoint motion (no planner, so every run prints the same numbers).
WAYPOINTS = [
    np.array([0.0, -1.57, 1.57, -1.57, -1.57, 0.0]),
    np.array([0.8, -1.20, 1.20, -1.00, -1.20, 0.5]),
    np.array([1.57, -1.57, 1.57, -1.57, -1.57, 0.0]),
]


V_MAX, A_MAX = 2.0, 3.0                                       # per joint [rad/s], [rad/s^2]


def planned_trajectory(jerk_limit=0.0):
    """TOPP-RA timing of the waypoints, sampled at the controller rate. With a ``jerk_limit`` [rad/s^3], Ruckig's
    jerk-limited timing instead (it stops at the middle waypoint, as chapter 09 explains)."""
    v_max, a_max = np.full(6, V_MAX), np.full(6, A_MAX)
    if jerk_limit > 0:
        from parameterization import (
            RuckigTimeParameterizer,  # only here: notebook 10 imports this demo without Ruckig
        )

        t, q = RuckigTimeParameterizer(v_max, a_max, np.full(6, jerk_limit)).compute(WAYPOINTS, dt=DT)
        uniform = np.linspace(0.0, t[-1], int(round(t[-1] / DT)) + 1)   # Ruckig also samples each waypoint exactly
        return uniform, np.array([np.interp(uniform, t, q[:, j]) for j in range(6)]).T
    duration = ToppraTimeParameterizer(v_max, a_max).compute(WAYPOINTS)[0][-1]
    n = int(round(duration / DT)) + 1
    t, q = ToppraTimeParameterizer(v_max, a_max, n_samples=n).compute(WAYPOINTS)
    return t, q


def what_the_controller_receives(t, q, waypoint_dt, latency):
    """The reference as the motors see it: maybe only every `waypoint_dt` seconds (straight lines in between),
    maybe `latency` seconds late. Velocity and acceleration are differentiated from that reference."""
    q_cmd = q
    if waypoint_dt > 0:
        t_sparse = np.arange(0.0, t[-1] + waypoint_dt, waypoint_dt).clip(max=t[-1])
        q_sparse = np.array([np.interp(t_sparse, t, q[:, j]) for j in range(6)]).T
        q_cmd = np.array([np.interp(t, t_sparse, q_sparse[:, j]) for j in range(6)]).T
    if latency > 0:
        q_cmd = np.array([np.interp(t - latency, t, q_cmd[:, j]) for j in range(6)]).T  # holds q0 at first
    qd_cmd = np.gradient(q_cmd, DT, axis=0)
    qdd_cmd = np.gradient(qd_cmd, DT, axis=0)
    return q_cmd, qd_cmd, qdd_cmd


def simulate(q_cmd, qd_cmd, qdd_cmd, feedforward, model_error):
    """Run the joint motors under the controller. Returns the actual joint positions over time."""
    J_model = INERTIA / (1.0 + model_error)                   # what the controller believes
    kp, kd = J_model * OMEGA**2, J_model * 2.0 * DAMPING * OMEGA
    q, qd = q_cmd[0].copy(), np.zeros(6)
    actual = np.empty_like(q_cmd)
    for k in range(len(q_cmd)):
        actual[k] = q
        torque = kp * (q_cmd[k] - q) + kd * (qd_cmd[k] - qd)
        if feedforward:
            torque += J_model * qdd_cmd[k] + FRICTION * qd_cmd[k]
        qdd = (torque - FRICTION * qd) / INERTIA              # the real motor
        qd = qd + qdd * DT                                    # semi-implicit Euler
        q = q + qd * DT
    return actual


def main():
    parser = argparse.ArgumentParser(description="Simulate a joint controller tracking a TOPP-RA trajectory")
    parser.add_argument("--no-feedforward", action="store_true", help="feedback only (PD)")
    parser.add_argument("--waypoint-dt", type=float, default=0.0,
                        help="send the controller a waypoint only every this many seconds (0 = every 1 ms)")
    parser.add_argument("--latency", type=float, default=0.0, help="delay before commands reach the motors [s]")
    parser.add_argument("--model-error", type=float, default=0.1,
                        help="how wrong the controller's inertia model is (0.1 = real motors 10 %% heavier)")
    parser.add_argument("--jerk-limit", type=float, default=0.0,
                        help="time the waypoints with Ruckig under this jerk limit [rad/s^3] (0 = TOPP-RA)")
    parser.add_argument("--headless", action="store_true", help="print only, no plot window (used by CI)")
    args = parser.parse_args()
    headless = args.headless or bool(os.environ.get("HEADLESS"))

    t, q_plan = planned_trajectory(args.jerk_limit)
    q_cmd, qd_cmd, qdd_cmd = what_the_controller_receives(t, q_plan, args.waypoint_dt, args.latency)
    q_actual = simulate(q_cmd, qd_cmd, qdd_cmd, not args.no_feedforward, args.model_error)

    error = np.degrees(np.abs(q_actual - q_plan))             # how far the arm is from the PLAN
    worst_joint = int(np.argmax(error.max(axis=0)))
    timing = (f"Ruckig, j_max {args.jerk_limit:g} rad/s^3, a stop at the middle waypoint" if args.jerk_limit > 0
              else "TOPP-RA: the acceleration jumps, unbounded jerk")
    print(f"Trajectory: {len(WAYPOINTS)} waypoints, {t[-1]:.2f} s ({timing}; v_max {V_MAX:g} rad/s, "
          f"a_max {A_MAX:g} rad/s^2)")
    print(f"Controller: PD at 1 kHz (bandwidth {OMEGA:.0f} rad/s)"
          f"{'' if args.no_feedforward else ' + feedforward'}, model {args.model_error:.0%} off"
          f"{f', waypoints every {args.waypoint_dt * 1000:.0f} ms' if args.waypoint_dt else ''}"
          f"{f', {args.latency * 1000:.0f} ms latency' if args.latency else ''}")
    print(f"Max tracking error: {error.max():.2f} deg (joint {worst_joint + 1}), "
          f"RMS {np.sqrt(np.mean(error**2)):.2f} deg")

    if not headless:
        import matplotlib.pyplot as plt
        plt.plot(t, error)
        plt.xlabel("time [s]")
        plt.ylabel("|actual - planned| [deg]")
        plt.title("Tracking error per joint")
        plt.legend([f"joint {j + 1}" for j in range(6)])
        plt.show()


if __name__ == "__main__":
    main()
