"""Closed-form IK for the UR chain used by :class:`URDFKinematics`.

The UR arm has three parallel shoulder/elbow/wrist-1 axes. Resolve the
shoulder side, decompose the wrist orientation, then solve a planar triangle
for each elbow side: at most 2 x 2 x 2 branches, without numerical search.
This follows the geometric approach of Kelsey P. Hawkins (2013), using this
repository's joint frames rather than copying a second set of DH dimensions.
Reference: https://hdl.handle.net/1853/50782
"""

import numpy as np

from core.kinematics.urdf_kinematics import (
    URDFKinematics,
    _axis_rotation,
)


def _ry(angle):
    return _axis_rotation([0., 1., 0.], angle)


def _rz(angle):
    return _axis_rotation([0., 0., 1.], angle)


def _unit_interval(value):
    """Clamp roundoff at a reach boundary, not genuinely unreachable poses."""
    if abs(value) > 1 + 1e-12:
        return None
    if abs(abs(value)-1) < 1e-12:
        return float(np.sign(value))
    return float(value)


def _reachable_pitch(x, z, wrist_offset, upper_arm, forearm, desired):
    """The pitch closest to ``desired`` that puts the wrist centre within the elbow's reach.

    The wrist centre is (x, z) - wrist_offset*(sin p, cos p). Its squared distance from the
    shoulder is R^2 + d^2 - 2 d R cos(p - phi), with R, phi the polar form of (x, z), so the
    pitches it can reach form an interval of |p - phi| around phi. Returns ``desired``
    itself when it already lies inside; returns it unchanged if nothing is reachable.
    """
    radius, d = np.hypot(x, z), wrist_offset
    if radius == 0 or d == 0:
        return desired
    phi = np.arctan2(x, z)
    near, far = (upper_arm - forearm)**2, (upper_arm + forearm)**2
    cos_far = (radius*radius + d*d - far) / (2*d*radius)     # cos(p - phi) at full reach
    cos_near = (radius*radius + d*d - near) / (2*d*radius)   # ... at the folded limit
    if cos_far > 1 or cos_near < -1:
        return desired                                        # unreachable for every pitch
    smallest = np.arccos(min(cos_near, 1.0))                  # |p - phi| bounds
    largest = np.arccos(max(cos_far, -1.0))
    offset = (desired - phi + np.pi) % (2*np.pi) - np.pi
    if smallest <= abs(offset) <= largest:
        return desired                                        # exactly as given: no roundoff
    clamped = np.clip(abs(offset), smallest, largest)
    return phi + (clamped if offset >= 0 else -clamped)


class URKinematics:
    """Enumerate distinct finite IK branches for the shared URDF FK model.

    Returned angles lie in [-pi, pi). Joint limits and collisions are applied
    by IKSolver. At a wrist singularity infinitely many wrist angles are
    equivalent; wrist_angle chooses one representative, not an infinite list.
    """

    def __init__(self, kinematics=None):
        self.kinematics = kinematics if kinematics is not None else URDFKinematics()
        joints = self.kinematics.joints
        xyz = np.asarray([joint.xyz for joint in joints])
        axes = np.asarray([joint.axis for joint in joints])
        rpy = np.asarray([joint.rpy for joint in joints])
        expected_axes = [[0, 0, 1], [0, 1, 0], [0, 1, 0],
                         [0, 1, 0], [0, 0, 1], [0, 1, 0]]
        permitted_rpy = np.zeros((6, 3))
        permitted_rpy[[1, 3], 1] = rpy[[1, 3], 1]
        permitted_xyz = np.zeros((6, 3))
        permitted_xyz[[0, 2, 3, 5], 2] = xyz[[0, 2, 3, 5], 2]
        permitted_xyz[[1, 2, 4], 1] = xyz[[1, 2, 4], 1]
        if (not np.allclose(axes, expected_axes, atol=1e-12, rtol=0)
                or not np.allclose(rpy, permitted_rpy, atol=1e-12, rtol=0)
                or not np.allclose(xyz, permitted_xyz, atol=1e-12, rtol=0)
                or xyz[2, 2] <= 0 or xyz[3, 2] <= 0 or xyz[:5, 1].sum() == 0):
            raise ValueError('Analytic IK requires the parallel-axis UR joint layout')
        self.base_height = xyz[0, 2]
        self.upper_arm = xyz[2, 2]
        self.forearm = xyz[3, 2]
        self.lateral = xyz[:5, 1].sum()
        self.wrist_offset = xyz[5, 2]
        self.shoulder_pitch = joints[1].rpy[1]
        self.wrist_pitch = joints[3].rpy[1]
        self._tool_inverse = np.linalg.inv(self.kinematics.tool_transform)

    def _elbow(self, target, pitch):
        """Wrist-centre position (x, z) in the arm's plane for this pitch, and cos(q3), or
        None for cos(q3) if the elbow cannot reach it."""
        planar = target - self.wrist_offset*np.array([np.sin(pitch), 0, np.cos(pitch)])
        x, z = planar[0], planar[2]
        a, b = self.upper_arm, self.forearm
        return x, z, _unit_interval((x*x+z*z-a*a-b*b)/(2*a*b))

    def inverse_kinematics(self, pose, wrist_angle=0.0):
        """Return an (N,6) array, or (0,6) when no branch reaches the pose.

        Every returned branch is checked against the same FK chain. Malformed
        or nonrigid poses raise ValueError; unreachable rigid poses return no
        solutions. No NaN rows, fabricated branches, or iterative refinement.
        """
        pose = np.asarray(pose, dtype=float)
        if (pose.shape != (4, 4) or not np.isfinite(pose).all()
                or not np.allclose(pose[3], [0, 0, 0, 1], atol=1e-10, rtol=0)):
            raise ValueError("Pose must be a finite 4x4 homogeneous transform")
        rotation = pose[:3, :3]
        if (not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-9, rtol=0)
                or not np.isclose(np.linalg.det(rotation), 1, atol=1e-9, rtol=0)):
            raise ValueError("Pose rotation must be a proper orthonormal matrix")
        if not np.isfinite(wrist_angle):
            raise ValueError("The singular-wrist representative must be finite")

        # Remove the fixed tool transform first. The remaining point has a
        # constant lateral offset from the plane of the three parallel axes.
        wrist = pose @ self._tool_inverse
        position = wrist[:3, 3]
        radius = np.hypot(position[0], position[1])
        if radius == 0:
            return np.empty((0, 6))
        ratio = _unit_interval(self.lateral / radius)
        if ratio is None:
            return np.empty((0, 6))
        direction = np.arctan2(position[1], position[0])
        offset = np.arcsin(ratio)
        solutions = []

        for q1 in [direction-offset, direction+offset-np.pi]:
            base_rotation = _rz(-q1)
            local_rotation = base_rotation @ wrist[:3, :3]
            # R_local = Ry(total_pitch) Rz(q5) Ry(q6). Using atan2 rather
            # than acos keeps small wrist angles numerically distinguishable.
            sin5 = np.hypot(local_rotation[1, 0], local_rotation[1, 2])
            wrist_bend = np.arctan2(sin5, local_rotation[1, 1])
            bends = [wrist_bend] if sin5 < 1e-10 else [wrist_bend, -wrist_bend]
            for q5 in bends:
                if sin5 < 1e-10:
                    q6 = wrist_angle
                else:
                    sign = np.sign(q5)
                    q6 = np.arctan2(sign*local_rotation[1, 2], sign*local_rotation[1, 0])
                # Recover the combined pitch from a full rotation, avoiding
                # division by a tiny sin(q5) near the wrist singularity.
                pitch_rotation = local_rotation @ _ry(-q6) @ _rz(-q5)
                pitch = np.arctan2(pitch_rotation[0, 2], pitch_rotation[2, 2])
                target = base_rotation @ position - [0, self.lateral, self.base_height]
                a, b = self.upper_arm, self.forearm
                x, z, cos3 = self._elbow(target, pitch)
                if cos3 is None:
                    # Near a wrist singularity axes 2, 3, 4 and 6 are (almost) parallel, so
                    # only pitch + q6 (pitch - q6 at q5 = pi) is well determined; how it
                    # splits comes from wrist_angle (exactly singular) or from roundoff
                    # amplified by 1/sin(q5). If the split leaves the wrist centre out of the
                    # elbow's reach, take the nearest pitch within reach and give the
                    # difference to q6 (issue #78). The trade is exact only at sin(q5) = 0;
                    # elsewhere it tilts the tool by about sin(q5) * shift, so a branch that
                    # would need more than the FK check's 1e-9 is genuinely out of reach.
                    reachable = _reachable_pitch(target[0], target[2], self.wrist_offset, a, b, pitch)
                    if reachable == pitch or sin5 * abs(reachable - pitch) > 1e-9:
                        continue
                    q6 -= np.sign(np.cos(q5)) * (reachable - pitch)
                    pitch = reachable
                    x, z, cos3 = self._elbow(target, pitch)
                    if cos3 is None:
                        continue
                elbow = np.arccos(cos3)
                for q3 in [elbow, -elbow]:
                    shoulder = np.arctan2(x, z) - np.arctan2(b*np.sin(q3), a+b*np.cos(q3))
                    q2 = shoulder - self.shoulder_pitch
                    q4 = pitch - shoulder - q3 - self.wrist_pitch
                    q = (np.array([q1, q2, q3, q4, q5, q6])+np.pi) % (2*np.pi)-np.pi
                    if not np.allclose(self.kinematics.forward_kinematics(q), pose, atol=1e-9, rtol=0):
                        continue
                    # Elbow/shoulder branches merge on singular boundaries.
                    if any(np.all(np.abs((q-other+np.pi) % (2*np.pi)-np.pi) < 1e-8)
                           for other in solutions):
                        continue
                    solutions.append(q)
        return np.asarray(solutions).reshape(-1, 6)
