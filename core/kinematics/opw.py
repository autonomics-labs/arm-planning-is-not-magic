"""
OPW Kinematics wrapper.

OPW provides closed-form inverse kinematics for industrial 6R arms.

This module intentionally:
- Does NOT do planning
- Does NOT do collision checking
- Does NOT choose solutions

It only answers:
"Given a pose, what joint configurations are kinematically valid?"
"""

import math
from typing import Optional

import numpy as np

from core.kinematics.opw_parameters import OPWParameters
from core.robot_model import RobotModel


class OPWKinematics:
    """
    OPW closed-form inverse kinematics for 6DOF industrial robots.

    Based on the algorithm from opw_kinematics C++ library.
    Returns up to 8 kinematically unique solutions.
    """

    def __init__(self, robot_model: RobotModel, params: Optional[OPWParameters] = None):
        """Initialize the OPW kinematics solver."""
        self.robot = robot_model
        if self.robot.dof() != 6:
            raise ValueError('OPW kinematics only supports 6DOF arms')

        if params is None:
            params = OPWParameters()
        self.params = params

        # Precompute scalar kinematic constants for zero-overhead calls
        self._a1 = float(params.a1)
        self._a2 = float(params.a2)
        self._b = float(params.b)
        self._c1 = float(params.c1)
        self._c2 = float(params.c2)
        self._c3 = float(params.c3)
        self._c4 = float(params.c4)
        self._offsets = tuple(float(v) for v in params.offsets)
        self._signs = tuple(float(v) for v in params.sign_corrections)
        self._kappa_2 = self._a2 * self._a2 + self._c3 * self._c3
        self._c2_2 = self._c2 * self._c2
        self._k = math.sqrt(self._kappa_2)
        self._psi3 = math.atan2(self._a2, self._c3)
        self._two_c2 = 2.0 * self._c2
        self._two_c2_k = 2.0 * self._c2 * self._k

    def inverse_kinematics(self, pose):
        """
        Compute all IK solutions for a desired end-effector pose.

        Args:
            pose: End-effector pose as 4x4 transformation matrix or dict with
                  'translation' (3,) and 'rotation' (3x3) or 'quaternion'

        Returns:
            Array of shape (8, 6) with up to 8 solutions. Invalid solutions
            contain NaN values.
        """
        if isinstance(pose, dict):
            T = self._pose_dict_to_matrix(pose)
        elif isinstance(pose, np.ndarray):
            if pose.shape == (4, 4):
                T = pose
            else:
                raise ValueError('Pose array must be 4x4 transformation matrix')
        else:
            raise ValueError('Pose must be 4x4 array or dict with translation/rotation')

        r00, r01, r02, px = float(T[0, 0]), float(T[0, 1]), float(T[0, 2]), float(T[0, 3])
        r10, r11, r12, py = float(T[1, 0]), float(T[1, 1]), float(T[1, 2]), float(T[1, 3])
        r20, r21, r22, pz = float(T[2, 0]), float(T[2, 1]), float(T[2, 2]), float(T[2, 3])

        a1, b, c1 = self._a1, self._b, self._c1
        c4 = self._c4
        cx = px - c4 * r02
        cy = py - c4 * r12
        cz = pz - c4 * r22

        d_xy = cx * cx + cy * cy - b * b
        if d_xy < 0.0:
            return np.full((8, 6), np.nan)
        nx1 = math.sqrt(d_xy) - a1

        tmp1 = math.atan2(cy, cx)
        tmp2 = math.atan2(b, nx1 + a1)
        t1_i = tmp1 - tmp2
        t1_ii = tmp1 + tmp2 - math.pi

        tmp3 = cz - c1
        s1_2 = nx1 * nx1 + tmp3 * tmp3
        tmp4 = nx1 + 2.0 * a1
        s2_2 = tmp4 * tmp4 + tmp3 * tmp3
        s1 = math.sqrt(s1_2)
        s2 = math.sqrt(s2_2)

        nan = float('nan')
        kappa_2 = self._kappa_2
        c2_2 = self._c2_2
        two_c2 = self._two_c2
        tmp9 = self._two_c2_k

        u1 = (s1_2 + c2_2 - kappa_2) / (two_c2 * s1) if s1 != 0.0 else nan
        u2 = (s2_2 + c2_2 - kappa_2) / (two_c2 * s2) if s2 != 0.0 else nan
        v1 = (s1_2 - c2_2 - kappa_2) / tmp9 if tmp9 != 0.0 else nan
        v2 = (s2_2 - c2_2 - kappa_2) / tmp9 if tmp9 != 0.0 else nan

        ac_u1 = math.acos(u1) if -1.0 <= u1 <= 1.0 else nan
        ac_u2 = math.acos(u2) if -1.0 <= u2 <= 1.0 else nan
        ac_v1 = math.acos(v1) if -1.0 <= v1 <= 1.0 else nan
        ac_v2 = math.acos(v2) if -1.0 <= v2 <= 1.0 else nan

        at1 = math.atan2(nx1, tmp3)
        at2 = math.atan2(tmp4, tmp3)
        psi3 = self._psi3

        t2_0, t2_1 = -ac_u1 + at1, ac_u1 + at1
        t2_2, t2_3 = -ac_u2 - at2, ac_u2 - at2
        t3_0, t3_1 = ac_v1 - psi3, -ac_v1 - psi3
        t3_2, t3_3 = ac_v2 - psi3, -ac_v2 - psi3

        s1_i, c1_i = math.sin(t1_i), math.cos(t1_i)
        s1_ii, c1_ii = math.sin(t1_ii), math.cos(t1_ii)

        o0, o1, o2, o3, o4, o5 = self._offsets
        sc0, sc1, sc2, sc3, sc4, sc5 = self._signs

        solutions = np.empty((8, 6), dtype=float)
        branches = (
            (t1_i, s1_i, c1_i, t2_0, t3_0),
            (t1_i, s1_i, c1_i, t2_1, t3_1),
            (t1_ii, s1_ii, c1_ii, t2_2, t3_2),
            (t1_ii, s1_ii, c1_ii, t2_3, t3_3),
        )
        for k, (th1, sn1, cs1, th2, th3) in enumerate(branches):
            if math.isnan(th2) or math.isnan(th3):
                solutions[k, :] = nan
                solutions[k + 4, :] = nan
                continue
            a23 = th2 + th3
            s23 = math.sin(a23)
            c23 = math.cos(a23)
            m = r02 * s23 * cs1 + r12 * s23 * sn1 + r22 * c23
            th4 = math.atan2(
                r12 * cs1 - r02 * sn1,
                r02 * c23 * cs1 + r12 * c23 * sn1 - r22 * s23,
            )
            clamped = 1.0 - m * m
            th5 = math.atan2(math.sqrt(clamped) if clamped > 0.0 else 0.0, m)
            th6 = math.atan2(
                r01 * s23 * cs1 + r11 * s23 * sn1 + r21 * c23,
                -r00 * s23 * cs1 - r10 * s23 * sn1 - r20 * c23,
            )

            j1 = (th1 + o0) * sc0
            j2 = (th2 + o1) * sc1
            j3 = (th3 + o2) * sc2
            solutions[k, 0] = j1
            solutions[k, 1] = j2
            solutions[k, 2] = j3
            solutions[k, 3] = (th4 + o3) * sc3
            solutions[k, 4] = (th5 + o4) * sc4
            solutions[k, 5] = (th6 + o5) * sc5

            solutions[k + 4, 0] = j1
            solutions[k + 4, 1] = j2
            solutions[k + 4, 2] = j3
            solutions[k + 4, 3] = (th4 + math.pi + o3) * sc3
            solutions[k + 4, 4] = (-th5 + o4) * sc4
            solutions[k + 4, 5] = (th6 - math.pi + o5) * sc5

        return solutions

    def _compute_fk_parts(self, q):
        """Compute scalar FK intermediates shared by forward_kinematics and link_positions."""
        o0, o1, o2, o3, o4, o5 = self._offsets
        sc0, sc1, sc2, sc3, sc4, sc5 = self._signs
        qc0 = float(q[0]) * sc0 - o0
        qc1 = float(q[1]) * sc1 - o1
        qc2 = float(q[2]) * sc2 - o2
        qc3 = float(q[3]) * sc3 - o3
        qc4 = float(q[4]) * sc4 - o4
        qc5 = float(q[5]) * sc5 - o5

        c0, s0 = math.cos(qc0), math.sin(qc0)
        c1, s1 = math.cos(qc1), math.sin(qc1)
        c2, s2 = math.cos(qc2), math.sin(qc2)
        c3, s3 = math.cos(qc3), math.sin(qc3)
        c4, s4 = math.cos(qc4), math.sin(qc4)
        c5, s5 = math.cos(qc5), math.sin(qc5)

        a12p = qc1 + qc2 + self._psi3
        cx1 = self._c2 * s1 + self._k * math.sin(a12p) + self._a1
        cz1 = self._c2 * c1 + self._k * math.cos(a12p)
        cx0 = cx1 * c0 - self._b * s0
        cy0 = cx1 * s0 + self._b * c0
        cz0 = cz1 + self._c1

        c12 = c1 * c2 - s1 * s2
        s12 = s1 * c2 + c1 * s2

        # r_0c = [[c0*c12, -s0, c0*s12], [s0*c12, c0, s0*s12], [-s12, 0, c12]]
        # r_ce
        e00 = c3 * c4 * c5 - s3 * s5
        e01 = -c3 * c4 * s5 - s3 * c5
        e02 = c3 * s4
        e10 = s3 * c4 * c5 + c3 * s5
        e11 = -s3 * c4 * s5 + c3 * c5
        e12 = s3 * s4
        e20 = -s4 * c5
        e21 = s4 * s5
        e22 = c4

        a00, a01, a02 = c0 * c12, -s0, c0 * s12
        a10, a11, a12 = s0 * c12, c0, s0 * s12
        a20, a22 = -s12, c12

        r00 = a00 * e00 + a01 * e10 + a02 * e20
        r01 = a00 * e01 + a01 * e11 + a02 * e21
        r02 = a00 * e02 + a01 * e12 + a02 * e22
        r10 = a10 * e00 + a11 * e10 + a12 * e20
        r11 = a10 * e01 + a11 * e11 + a12 * e21
        r12 = a10 * e02 + a11 * e12 + a12 * e22
        r20 = a20 * e00 + a22 * e20
        r21 = a20 * e01 + a22 * e21
        r22 = a20 * e02 + a22 * e22

        ux = cx0 + self._c4 * r02
        uy = cy0 + self._c4 * r12
        uz = cz0 + self._c4 * r22

        return (
            c0, s0, c1, s1, cx0, cy0, cz0,
            r00, r01, r02, r10, r11, r12, r20, r21, r22,
            ux, uy, uz,
        )

    def forward_kinematics(self, q):
        """
        Compute forward kinematics for a joint configuration.

        Args:
            q: Joint configuration, shape (6,)

        Returns:
            4x4 transformation matrix
        """
        (
            _, _, _, _, _, _, _,
            r00, r01, r02, r10, r11, r12, r20, r21, r22,
            ux, uy, uz,
        ) = self._compute_fk_parts(q)
        return np.array([
            [r00, r01, r02, ux],
            [r10, r11, r12, uy],
            [r20, r21, r22, uz],
            [0.0, 0.0, 0.0, 1.0],
        ], dtype=float)

    def link_positions(self, q: np.ndarray) -> np.ndarray:
        """Return world-space positions of 5 key link frames: base, shoulder, elbow, wrist, EE."""
        (
            c0, s0, c1, s1, cx0, cy0, cz0,
            _, _, _, _, _, _, _, _, _,
            ux, uy, uz,
        ) = self._compute_fk_parts(q)
        a1, b, c1_len, c2 = self._a1, self._b, self._c1, self._c2
        elbow_x1 = a1 + c2 * s1
        return np.array([
            [0.0, 0.0, 0.0],
            [a1 * c0 - b * s0, a1 * s0 + b * c0, c1_len],
            [elbow_x1 * c0 - b * s0, elbow_x1 * s0 + b * c0, c1_len + c2 * c1],
            [cx0, cy0, cz0],
            [ux, uy, uz],
        ], dtype=float)

    def _pose_dict_to_matrix(self, pose):
        """Convert pose dict to 4x4 transformation matrix."""
        T = np.eye(4)
        T[:3, 3] = np.array(pose['translation'])

        if 'rotation' in pose:
            T[:3, :3] = np.array(pose['rotation'])
        elif 'quaternion' in pose:
            q = np.array(pose['quaternion'])
            # Convert quaternion to rotation matrix
            w, x, y, z = q
            T[:3, :3] = np.array([
                [1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w)],
                [2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w)],
                [2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)],
            ])
        else:
            raise ValueError('Pose dict must have rotation or quaternion')

        return T

    def solve(self, pose):
        """
        Compute all IK solutions for a desired end-effector pose.

        Args:
            pose: End-effector pose (4x4 matrix, or dict with translation/rotation)

        Returns:
            List of valid joint vectors, each shape (6,)
        """
        solutions = self.inverse_kinematics(pose)
        # Filter out NaN solutions
        valid = []
        for sol in solutions:
            if not np.any(np.isnan(sol)):
                valid.append(sol)
        return valid

    def filter_joint_limits(self, solutions):
        """Discard solutions outside joint limits."""
        lower, upper = self.robot.joint_limits()
        valid = []
        for q in solutions:
            if np.all(q >= lower) and np.all(q <= upper):
                valid.append(q)
        return valid
