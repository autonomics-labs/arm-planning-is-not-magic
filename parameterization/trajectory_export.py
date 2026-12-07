"""
Save a timed trajectory for other tools: a CSV for spreadsheets and plots, and a JSON file shaped
like ROS 2's ``trajectory_msgs/JointTrajectory`` for a robot controller (no ROS import needed).

    t, q, qd, qdd = ToppraTimeParameterizer(v_max, a_max).compute(path, derivatives=True)
    names = [joint.name for joint in UR5RobotModel().kinematics.joints]
    save_joint_trajectory("plan.json", t, q, qd, qdd, joint_names=names)
    save_csv("plan.csv", t, q, qd, qdd, joint_names=names)

The JSON uses the message's own field names, so it is also valid YAML for ``ros2 topic pub``:

    {"header": {"stamp": {"sec": 0, "nanosec": 0}, "frame_id": ""},
     "joint_names": ["shoulder_pan_joint", ...],
     "points": [{"positions": [...], "velocities": [...], "accelerations": [...], "effort": [],
                 "time_from_start": {"sec": 1, "nanosec": 250000000}}, ...]}

Pass the parameterizer's own velocities and accelerations rather than differentiating the
positions: they are exact, and a controller interpolates between points with them.
"""

import json

import numpy as np

NANOSECONDS = 1_000_000_000


def _checked(t, q, qd, qdd, joint_names):
    """The arrays as floats, after checking their shapes, values and the time stamps."""
    t, q = np.asarray(t, dtype=float), np.asarray(q, dtype=float)
    if t.ndim != 1 or len(t) < 1 or q.ndim != 2 or q.shape[0] != len(t):
        raise ValueError("t must be a nonempty vector and q an array with one row per time stamp")
    if len(joint_names) != q.shape[1]:
        raise ValueError(f"Need one joint name per column of q ({q.shape[1]}), got {len(joint_names)}")
    derivatives = [None if x is None else np.asarray(x, dtype=float) for x in (qd, qdd)]
    if any(x is not None and x.shape != q.shape for x in derivatives):
        raise ValueError("Velocities and accelerations must have the same shape as the positions")
    if not all(np.isfinite(x).all() for x in [t, q, *derivatives] if x is not None):
        raise ValueError("The trajectory must contain only finite values")
    if t[0] < 0 or np.any(np.diff(t) <= 0):
        raise ValueError("Time stamps must start at or after 0 and strictly increase")
    return (t, q, *derivatives)


def joint_trajectory(t, q, qd=None, qdd=None, *, joint_names):
    """A ``trajectory_msgs/JointTrajectory``-shaped dict, one point per time stamp.

    Velocities and accelerations are optional: left out, they are empty lists, which ROS reads as
    "not given". ``time_from_start`` is rounded to the nanosecond.
    """
    t, q, qd, qdd = _checked(t, q, qd, qdd, joint_names)
    nanoseconds = [int(round(time * NANOSECONDS)) for time in t]
    if any(b <= a for a, b in zip(nanoseconds, nanoseconds[1:])):
        raise ValueError("Time stamps closer than a nanosecond cannot be told apart in a JointTrajectory")
    points = []
    for k, ns in enumerate(nanoseconds):
        sec, nanosec = divmod(ns, NANOSECONDS)
        points.append({
            "positions": q[k].tolist(),
            "velocities": [] if qd is None else qd[k].tolist(),
            "accelerations": [] if qdd is None else qdd[k].tolist(),
            "effort": [],
            "time_from_start": {"sec": sec, "nanosec": nanosec},
        })
    return {"header": {"stamp": {"sec": 0, "nanosec": 0}, "frame_id": ""},
            "joint_names": list(joint_names), "points": points}


def save_joint_trajectory(file, t, q, qd=None, qdd=None, *, joint_names):
    """Write ``joint_trajectory(...)`` to ``file`` as JSON."""
    with open(file, "w") as f:
        json.dump(joint_trajectory(t, q, qd, qdd, joint_names=joint_names), f, indent=1)
        f.write("\n")


def load_joint_trajectory(file):
    """Read a JointTrajectory JSON file back: ``(t, q, qd, qdd, joint_names)``.

    ``qd`` and ``qdd`` are None when the file leaves them empty.
    """
    with open(file) as f:
        message = json.load(f)
    points = message["points"]
    t = np.array([p["time_from_start"]["sec"] + p["time_from_start"]["nanosec"] / NANOSECONDS
                  for p in points])
    q = np.array([p["positions"] for p in points], dtype=float)
    qd, qdd = (np.array([p[key] for p in points], dtype=float) if all(p[key] for p in points) else None
               for key in ("velocities", "accelerations"))
    return t, q, qd, qdd, message["joint_names"]


def save_csv(file, t, q, qd=None, qdd=None, *, joint_names):
    """Write one row per time stamp: ``time``, then ``q_<joint>`` for each joint, then
    ``qd_<joint>`` and ``qdd_<joint>`` if given. Units: seconds, rad, rad/s, rad/s^2."""
    t, q, qd, qdd = _checked(t, q, qd, qdd, joint_names)
    columns, header = [t[:, None], q], ["time"] + [f"q_{name}" for name in joint_names]
    for prefix, values in (("qd", qd), ("qdd", qdd)):
        if values is not None:
            columns.append(values)
            header += [f"{prefix}_{name}" for name in joint_names]
    np.savetxt(file, np.hstack(columns), delimiter=",", header=",".join(header), comments="",
               fmt="%.17g")
