/**
 * Velocity kinematics of a planar 2-link arm (chapter 02): the Jacobian, its singular value decomposition,
 * Yoshikawa manipulability and Damped Least Squares. With the UR5's upper arm and forearm as the two links,
 * q2 = 0 or ±π is the UR5's elbow singularity (docs/02 section 6).
 */

import type { Vec2 } from "./planar2link";

/**
 * UR5 upper arm and forearm lengths [m]: the elbow and wrist_1 joint origins in robots/ur5/ur5.urdf. The golden data
 * (web/fixtures/jacobian_2link.json) is computed from the real URDF chain by tools/export_fixtures.py, which also
 * checks that the UR5's elbow plane is this 2-link arm.
 */
export const UR5_ELBOW_PLANE = { l1: 0.425, l2: 0.39225 } as const;

export type Mat2 = [[number, number], [number, number]];

/** J(q): tool velocity [m/s] per joint velocity [rad/s]. */
export function jacobian2(l1: number, l2: number, q1: number, q2: number): Mat2 {
  const s1 = Math.sin(q1), c1 = Math.cos(q1), s12 = Math.sin(q1 + q2), c12 = Math.cos(q1 + q2);
  return [
    [-l1 * s1 - l2 * s12, -l2 * s12],
    [l1 * c1 + l2 * c12, l2 * c12],
  ];
}

export interface Ellipse {
  /** Semi-axes: the largest and smallest tool speed per unit joint speed (singular values, s1 >= s2 >= 0). */
  s1: number;
  s2: number;
  /** Direction of the long axis (the first left singular vector) [rad]. */
  angle: number;
}

/**
 * The unit ball of joint velocities maps to this ellipse of tool velocities. Closed-form SVD of a 2x2 matrix:
 * J = R(phi) diag(Q + R, Q - R) R(theta), so phi is the long axis and |Q - R| the short semi-axis.
 */
export function velocityEllipse(J: Mat2): Ellipse {
  const [[a, b], [c, d]] = J;
  const e = (a + d) / 2, f = (a - d) / 2, g = (c + b) / 2, h = (c - b) / 2;
  const q = Math.hypot(e, h), r = Math.hypot(f, g);
  const phi = (Math.atan2(h, e) + Math.atan2(g, f)) / 2;
  return { s1: q + r, s2: Math.abs(q - r), angle: phi };
}

/** Yoshikawa manipulability w = sqrt(det(J J^T)) = |det J| = s1 * s2 (zero exactly at a singularity). */
export function manipulability(J: Mat2): number {
  return Math.abs(J[0][0] * J[1][1] - J[0][1] * J[1][0]);
}

/**
 * Joint velocity for tool velocity v by Damped Least Squares, qd = J^T (J J^T + lambda^2 I)^-1 v.
 * lambda = 0 is the plain inverse, which blows up near a singularity; lambda > 0 keeps it bounded.
 */
export function dlsJointVelocity(J: Mat2, v: Vec2, lambda: number): Vec2 {
  const [[a, b], [c, d]] = J;
  const l2 = lambda * lambda;
  const m00 = a * a + b * b + l2, m01 = a * c + b * d, m11 = c * c + d * d + l2; // J J^T + lambda^2 I
  const det = m00 * m11 - m01 * m01;
  // Singular to within rounding (s2 < 1e-6 s1; only possible with lambda ~ 0): no finite joint velocity gives v,
  // and the formula would return rounding noise (at an exact singularity J^T (J J^T)^-1 v can cancel to ~0,
  // which would look like the opposite). For this arm s2 < 1e-6 s1 already means > 10^5 rad/s.
  if (det <= 1e-12 * (m00 + m11) ** 2) return [Infinity, Infinity];
  const y0 = (m11 * v[0] - m01 * v[1]) / det, y1 = (m00 * v[1] - m01 * v[0]) / det;
  return [a * y0 + c * y1, b * y0 + d * y1];
}
