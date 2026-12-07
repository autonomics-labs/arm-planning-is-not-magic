"""
URDF-based forward kinematics for the UR5.

This implements FK by walking the exact joint chain from robots/ur5/ur5.urdf,
matching PyBullet's FK exactly. OPW is used for IK; this is used for FK.

Key insight: OPW is an approximate analytical IK solver. It works well for
finding joint angles but has an inherent approximation error for FK on robots
(like UR5) that don't have a true spherical wrist. This URDF-based FK has
zero approximation error relative to the URDF geometry.
"""

import math

import numpy as np


def _rpy_to_matrix(roll, pitch, yaw):
    """Convert RPY angles to rotation matrix (Rz @ Ry @ Rx convention)."""
    cx, cy, cz = np.cos(roll), np.cos(pitch), np.cos(yaw)
    sx, sy, sz = np.sin(roll), np.sin(pitch), np.sin(yaw)
    return np.array([
        [cz*cy, cz*sy*sx - sz*cx, cz*sy*cx + sz*sx],
        [sz*cy, sz*sy*sx + cz*cx, sz*sy*cx - cz*sx],
        [-sy,   cy*sx,             cy*cx],
    ])


def _axis_rotation(axis, angle):
    """Rotation matrix for angle around unit axis."""
    x, y, z = axis
    c, s = np.cos(angle), np.sin(angle)
    t = 1 - c
    return np.array([
        [t*x*x + c,   t*x*y - s*z, t*x*z + s*y],
        [t*x*y + s*z, t*y*y + c,   t*y*z - s*x],
        [t*x*z - s*y, t*y*z + s*x, t*z*z + c],
    ])


def _transform(xyz, R):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = xyz
    return T


def _make_4x4(
    r00: float, r01: float, r02: float,
    r10: float, r11: float, r12: float,
    r20: float, r21: float, r22: float,
    px: float, py: float, pz: float,
) -> np.ndarray:
    """Build a 4x4 homogeneous transform matrix from scalar components."""
    return np.array([
        [r00, r01, r02, px],
        [r10, r11, r12, py],
        [r20, r21, r22, pz],
        [0.0, 0.0, 0.0, 1.0],
    ], dtype=float)


class URDFKinematics:
    """
    Forward kinematics for UR5 derived directly from the URDF joint chain.

    Matches robots/ur5/ur5.urdf exactly. Zero approximation error.
    """

    # Joint definitions: (xyz, rpy, axis) — from robots/ur5/ur5.urdf
    _JOINTS = [
        ([0, 0, 0.089159],    [0, 0, 0],               [0, 0, 1]),  # shoulder_pan
        ([0, 0.13585, 0],     [0, np.pi/2, 0],          [0, 1, 0]),  # shoulder_lift
        ([0, -0.1197, 0.425], [0, 0, 0],                [0, 1, 0]),  # elbow
        ([0, 0, 0.39225],     [0, np.pi/2, 0],          [0, 1, 0]),  # wrist_1
        ([0, 0.09465, 0],     [0, 0, 0],                [0, 0, 1]),  # wrist_2
        ([0, 0, 0.09465],     [0, 0, 0],                [0, 1, 0]),  # wrist_3
    ]
    # ee_fixed_joint (fixed, no joint angle)
    _EE_XYZ = [0, 0.0823, 0]
    _EE_RPY = [0, 0, np.pi/2]

    _LINK_NAMES = [
        'base_link',
        'shoulder_link',
        'upper_arm_link',
        'forearm_link',
        'wrist_1_link',
        'wrist_2_link',
        'wrist_3_link',
    ]

    # Precomputed static frame transforms: (tx, ty, tz, is_identity_R, flat_R_tuple, axis_index)
    _PRECOMPUTED_JOINTS = tuple(
        (
            float(xyz[0]),
            float(xyz[1]),
            float(xyz[2]),
            bool(rpy[0] == 0 and rpy[1] == 0 and rpy[2] == 0),
            tuple(float(v) for v in _rpy_to_matrix(*rpy).ravel()),
            2 if axis == [0, 0, 1] else (1 if axis == [0, 1, 0] else 0),
        )
        for xyz, rpy, axis in _JOINTS
    )
    _PRECOMPUTED_EE_XYZ = (float(_EE_XYZ[0]), float(_EE_XYZ[1]), float(_EE_XYZ[2]))
    _PRECOMPUTED_EE_R = tuple(float(v) for v in _rpy_to_matrix(*_EE_RPY).ravel())

    def _walk_chain(self, q: np.ndarray, mode: int):
        """Walk the URDF joint chain using precomputed static frames and scalar 3x3 math.

        mode=0: return 4x4 EE transform
        mode=1: return (9, 3) key link positions
        mode=2: return dict of all 4x4 link transforms
        """
        r00, r01, r02 = 1.0, 0.0, 0.0
        r10, r11, r12 = 0.0, 1.0, 0.0
        r20, r21, r22 = 0.0, 0.0, 1.0
        px = py = pz = 0.0

        positions = [(0.0, 0.0, 0.0)] if mode == 1 else None
        transforms = {'base_link': np.eye(4)} if mode == 2 else None
        link_names = self._LINK_NAMES

        for i, (tx, ty, tz, is_ident, rf, ax) in enumerate(self._PRECOMPUTED_JOINTS):
            px += r00 * tx + r01 * ty + r02 * tz
            py += r10 * tx + r11 * ty + r12 * tz
            pz += r20 * tx + r21 * ty + r22 * tz

            if not is_ident:
                f00, f01, f02, f10, f11, f12, f20, f21, f22 = rf
                r00, r01, r02, r10, r11, r12, r20, r21, r22 = (
                    r00 * f00 + r01 * f10 + r02 * f20,
                    r00 * f01 + r01 * f11 + r02 * f21,
                    r00 * f02 + r01 * f12 + r02 * f22,
                    r10 * f00 + r11 * f10 + r12 * f20,
                    r10 * f01 + r11 * f11 + r12 * f21,
                    r10 * f02 + r11 * f12 + r12 * f22,
                    r20 * f00 + r21 * f10 + r22 * f20,
                    r20 * f01 + r21 * f11 + r22 * f21,
                    r20 * f02 + r21 * f12 + r22 * f22,
                )

            ang = float(q[i])
            c = math.cos(ang)
            s = math.sin(ang)
            if ax == 2:
                r00, r01 = r00 * c + r01 * s, -r00 * s + r01 * c
                r10, r11 = r10 * c + r11 * s, -r10 * s + r11 * c
                r20, r21 = r20 * c + r21 * s, -r20 * s + r21 * c
            elif ax == 1:
                r00, r02 = r00 * c - r02 * s, r00 * s + r02 * c
                r10, r12 = r10 * c - r12 * s, r10 * s + r12 * c
                r20, r22 = r20 * c - r22 * s, r20 * s + r22 * c
            else:
                r01, r02 = r01 * c + r02 * s, -r01 * s + r02 * c
                r11, r12 = r11 * c + r12 * s, -r11 * s + r12 * c
                r21, r22 = r21 * c + r22 * s, -r21 * s + r22 * c

            if mode == 1:
                positions.append((px, py, pz))
                if i == 1:
                    # End of upper_arm_link box (0, 0, 0.425) before elbow lateral offset (-0.1197 Y)
                    positions.append((px + 0.425 * r02, py + 0.425 * r12, pz + 0.425 * r22))
            elif mode == 2:
                transforms[link_names[i + 1]] = _make_4x4(
                    r00, r01, r02, r10, r11, r12, r20, r21, r22, px, py, pz
                )

        ex, ey, ez = self._PRECOMPUTED_EE_XYZ
        px += r00 * ex + r01 * ey + r02 * ez
        py += r10 * ex + r11 * ey + r12 * ez
        pz += r20 * ex + r21 * ey + r22 * ez

        if mode == 1:
            positions.append((px, py, pz))
            return np.array(positions, dtype=float)

        f00, f01, f02, f10, f11, f12, f20, f21, f22 = self._PRECOMPUTED_EE_R
        r00, r01, r02, r10, r11, r12, r20, r21, r22 = (
            r00 * f00 + r01 * f10 + r02 * f20,
            r00 * f01 + r01 * f11 + r02 * f21,
            r00 * f02 + r01 * f12 + r02 * f22,
            r10 * f00 + r11 * f10 + r12 * f20,
            r10 * f01 + r11 * f11 + r12 * f21,
            r10 * f02 + r11 * f12 + r12 * f22,
            r20 * f00 + r21 * f10 + r22 * f20,
            r20 * f01 + r21 * f11 + r22 * f21,
            r20 * f02 + r21 * f12 + r22 * f22,
        )
        T_ee = _make_4x4(r00, r01, r02, r10, r11, r12, r20, r21, r22, px, py, pz)
        if mode == 0:
            return T_ee
        transforms['ee_link'] = T_ee
        return transforms

    def forward_kinematics(self, q: np.ndarray) -> np.ndarray:
        """
        Compute EE pose from joint angles.

        Args:
            q: Joint angles, shape (6,), in radians

        Returns:
            4x4 transformation matrix (EE pose in world frame)
        """
        return self._walk_chain(q, mode=0)

    def link_transforms(self, q: np.ndarray) -> dict:
        """
        Return world-frame 4x4 transform for every link including EE.

        Keys: 'base_link', 'shoulder_link', 'upper_arm_link',
              'forearm_link', 'wrist_1_link', 'wrist_2_link',
              'wrist_3_link', 'ee_link'
        """
        return self._walk_chain(q, mode=2)

    def link_positions(self, q: np.ndarray) -> np.ndarray:
        """
        Return world-space positions of 9 key points along the URDF link chain.

        Returns shape (9, 3): base, shoulder, upper_arm, upper_arm_end,
        forearm, wrist_1, wrist_2, wrist_3, end-effector.
        Used by collision managers to check the full robot body including wrists.
        """
        return self._walk_chain(q, mode=1)
