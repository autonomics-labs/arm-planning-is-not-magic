"""
Demo 09: TOPP-RA vs Ruckig on the same 3-waypoint path, with plots.

Prints a table, then plots joint positions, velocities, accelerations and jerks for
TOPP-RA (default smooth mode) and Ruckig. Three timings of one path:

    TOPP-RA, smooth           one curve, no stop at q_mid, acceleration jumps (unbounded jerk)
    TOPP-RA, stop at q_mid    rest-to-rest segments, like this repo's Ruckig wrapper
    Ruckig                    rest-to-rest segments with bounded jerk

so you can tell how much time the stop costs and how much the jerk limit costs.
Try: python demos/09_toppra_vs_ruckig.py --j-max 1000   (docs/09_ruckig_vs_toppra.md, "Break it")
     python demos/09_toppra_vs_ruckig.py --a-max 1000   (docs/08_toppra.md, "Break it")
"""

import argparse
import os
import sys

import matplotlib

if "--headless" in sys.argv or os.environ.get("HEADLESS"):
    matplotlib.use("Agg")

import matplotlib.pyplot as plt
import numpy as np

from parameterization.ruckig_parameterization import RuckigTimeParameterizer
from parameterization.toppra_parameterization import ToppraTimeParameterizer

# The same 3-waypoint path as notebooks/08_timing_comparison.ipynb
PATH = [
    np.zeros(6),
    np.array([0.3, -0.3, 0.2, -0.4, 0.1, 0.0]),
    np.array([0.5, -0.5, 0.3, -0.7, 0.2, 0.0]),
]


def derivatives(t, q):
    """Velocity, acceleration and jerk by finite differences (works for uneven time steps)."""
    vel = np.gradient(q, t, axis=0)
    acc = np.gradient(vel, t, axis=0)
    jerk = np.gradient(acc, t, axis=0)
    return vel, acc, jerk


def main():
    parser = argparse.ArgumentParser(description="Compare TOPP-RA vs Ruckig trajectories")
    parser.add_argument("--headless", action="store_true", help="Skip blocking plt.show()")
    parser.add_argument("--j-max", type=float, default=5.0, help="Ruckig jerk limit per joint [rad/s^3]")
    parser.add_argument("--a-max", type=float, default=2.0, help="acceleration limit per joint [rad/s^2]")
    args = parser.parse_args()
    headless = args.headless or bool(os.environ.get("HEADLESS"))

    v_max, a_max, j_max = np.full(6, 1.0), np.full(6, args.a_max), np.full(6, args.j_max)
    runs = {
        "TOPP-RA, smooth": ToppraTimeParameterizer(v_max, a_max, n_samples=500).compute(PATH),
        "TOPP-RA, stop at q_mid": ToppraTimeParameterizer(
            v_max, a_max, n_samples=500, mode="stop_at_waypoints").compute(PATH),
        "Ruckig": RuckigTimeParameterizer(v_max, a_max, j_max).compute(PATH, dt=0.005),
    }

    print(f"v_max = 1 rad/s, a_max = {args.a_max:g} rad/s^2, Ruckig j_max = {args.j_max:g} rad/s^3\n")
    print(f"{'':24s} {'duration':>9s} {'peak |acc|':>11s} {'peak |jerk|':>12s}")
    for name, (t, q) in runs.items():
        _, acc, jerk = derivatives(t, q)
        print(f"{name:24s} {t[-1]:7.2f} s {np.abs(acc).max():9.2f}   {np.abs(jerk).max():10.1f}")
    print("\nTOPP-RA's acceleration jumps between +a_max and -a_max, so its finite-difference jerk is")
    print("limited only by the sample spacing: in theory it is unbounded. Ruckig's stays at j_max")
    print("(the few percent above it are finite-difference noise).")

    # Plot TOPP-RA (smooth, the default) against Ruckig, joint by joint
    fig, axes = plt.subplots(4, 1, figsize=(12, 14), sharex=True)
    labels = ["Position [rad]", "Velocity [rad/s]", "Acceleration [rad/s^2]", "Jerk [rad/s^3]"]
    for (name, (t, q)), style in zip([("TOPP-RA", runs["TOPP-RA, smooth"]), ("Ruckig", runs["Ruckig"])],
                                     ["--", "-"]):
        series = (q, *derivatives(t, q))
        for ax, values in zip(axes, series):
            for joint in range(6):
                ax.plot(t, values[:, joint], style, label=f"{name} J{joint + 1}")
    for ax, label in zip(axes, labels):
        ax.set_ylabel(label)
        ax.grid(alpha=0.3)
    axes[3].set_ylim(-4 * args.j_max, 4 * args.j_max)  # TOPP-RA's jerk spikes would hide Ruckig's profile
    axes[0].legend(ncol=4, fontsize=7)
    axes[3].set_xlabel("Time [s]")
    fig.suptitle("TOPP-RA (dashed) vs Ruckig (solid)")

    if headless:
        plt.close(fig)
    else:
        plt.show()


if __name__ == "__main__":
    main()
