/**
 * 2-DOF planar robot arm forward/inverse kinematics, link-segment collision,
 * and fast C-space occupancy evaluation.
 *
 * Matches the Chapter 01 teaching model in `tools/make_figures.py`.
 */

export type Vec2 = [number, number];

export interface CircleObstacle {
  cx: number;
  cy: number;
  r: number;
  label?: string;
}

export interface ArmPose {
  base: Vec2;
  elbow: Vec2;
  ee: Vec2;
}

export interface CSpaceGrid {
  n: number;
  min: number;
  max: number;
  /** Row-major [row = theta2 index][col = theta1 index]: 1 = colliding, 0 = free. */
  occupied: Uint8Array;
}

export const DEFAULT_CHAPTER01_OBSTACLES: readonly CircleObstacle[] = [
  { cx: 0.9, cy: 0.7, r: 0.25, label: "Obstacle 1" },
  { cx: -0.65, cy: 0.8, r: 0.26, label: "Obstacle 2" },
];

/** Wrap an angle into (-pi, pi]. */
export function wrapToPi(angle: number): number {
  const twoPi = 2 * Math.PI;
  let wrapped = (angle + Math.PI) % twoPi;
  if (wrapped <= 0) wrapped += twoPi;
  return wrapped - Math.PI;
}

/** Shortest signed angle difference a - b in (-pi, pi]. */
export function angleDiff(a: number, b: number): number {
  return wrapToPi(a - b);
}

/**
 * Minimum distance from line segment AB to circle centered at (cx, cy) of radius r,
 * minus r (positive = apart, zero = touching, negative = overlapping).
 */
export function segmentCircleDistance(
  ax: number,
  ay: number,
  bx: number,
  by: number,
  cx: number,
  cy: number,
  r: number,
): number {
  const abx = bx - ax;
  const aby = by - ay;
  const denom = abx * abx + aby * aby;
  let t = 0;
  if (denom > 1e-18) {
    t = ((cx - ax) * abx + (cy - ay) * aby) / denom;
    if (t < 0) t = 0;
    else if (t > 1) t = 1;
  }
  const dx = ax + t * abx - cx;
  const dy = ay + t * aby - cy;
  return Math.hypot(dx, dy) - r;
}

export class Planar2LinkArm {
  readonly l1: number;
  readonly l2: number;
  readonly linkRadius: number;
  obstacles: CircleObstacle[];

  constructor(
    l1 = 1.0,
    l2 = 0.8,
    obstacles: readonly CircleObstacle[] = DEFAULT_CHAPTER01_OBSTACLES,
    linkRadius = 0.0,
  ) {
    this.l1 = l1;
    this.l2 = l2;
    this.linkRadius = linkRadius;
    this.obstacles = obstacles.map((obs) => ({ ...obs }));
  }

  /** Forward kinematics for joint angles q = [theta1, theta2]. */
  fk(q: Vec2): ArmPose {
    const t1 = q[0];
    const t12 = q[0] + q[1];
    const elbow: Vec2 = [this.l1 * Math.cos(t1), this.l1 * Math.sin(t1)];
    const ee: Vec2 = [elbow[0] + this.l2 * Math.cos(t12), elbow[1] + this.l2 * Math.sin(t12)];
    return { base: [0, 0], elbow, ee };
  }

  /** Analytic inverse kinematics returning up to 2 branches (elbow-down, elbow-up). */
  ik(x: number, y: number): Vec2[] {
    const d2 = x * x + y * y;
    const d = Math.sqrt(d2);
    const rMin = Math.abs(this.l1 - this.l2);
    const rMax = this.l1 + this.l2;
    if (d > rMax + 1e-9 || d < rMin - 1e-9 || d < 1e-12) {
      return [];
    }

    const rawCos = (d2 - this.l1 * this.l1 - this.l2 * this.l2) / (2 * this.l1 * this.l2);
    const cosQ2 = Math.max(-1, Math.min(1, rawCos));
    const q2Abs = Math.acos(cosQ2);
    const candidates = q2Abs < 1e-7 || Math.abs(q2Abs - Math.PI) < 1e-7 ? [q2Abs] : [q2Abs, -q2Abs];

    const phi = Math.atan2(y, x);
    return candidates.map((q2) => {
      const k1 = this.l1 + this.l2 * Math.cos(q2);
      const k2 = this.l2 * Math.sin(q2);
      const q1 = wrapToPi(phi - Math.atan2(k2, k1));
      return [q1, wrapToPi(q2)] as Vec2;
    });
  }

  /** Select the exact IK branch closest to `qRef` in joint space, or null if unreachable. */
  closestIk(x: number, y: number, qRef: Vec2): Vec2 | null {
    const sols = this.ik(x, y);
    if (sols.length === 0) return null;
    let best = sols[0];
    let bestDist = Infinity;
    for (const sol of sols) {
      const d = Math.hypot(angleDiff(sol[0], qRef[0]), angleDiff(sol[1], qRef[1]));
      if (d < bestDist) {
        bestDist = d;
        best = sol;
      }
    }
    return best;
  }

  /**
   * Solve IK for interactive cursor dragging: if (x, y) lies outside the reachable
   * annulus [|l1 - l2|, l1 + l2], project onto the nearest reachable radius.
   */
  solveDragTarget(x: number, y: number, qRef: Vec2): Vec2 {
    const d = Math.hypot(x, y);
    if (d < 1e-9) return [...qRef];
    const rMin = Math.abs(this.l1 - this.l2) + 1e-4;
    const rMax = this.l1 + this.l2 - 1e-4;
    const clampedD = Math.max(rMin, Math.min(rMax, d));
    const scale = clampedD / d;
    return this.closestIk(x * scale, y * scale, qRef) ?? [...qRef];
  }

  /** Minimum signed surface clearance across both arm links and all obstacles. */
  minClearance(q: Vec2): number {
    const { elbow, ee } = this.fk(q);
    let minC = Infinity;
    for (const obs of this.obstacles) {
      const d1 = segmentCircleDistance(0, 0, elbow[0], elbow[1], obs.cx, obs.cy, obs.r) - this.linkRadius;
      const d2 =
        segmentCircleDistance(elbow[0], elbow[1], ee[0], ee[1], obs.cx, obs.cy, obs.r) - this.linkRadius;
      if (d1 < minC) minC = d1;
      if (d2 < minC) minC = d2;
    }
    return minC;
  }

  /** True if either upper arm or forearm touches/intersects any obstacle. */
  inCollision(q: Vec2): boolean {
    const { elbow, ee } = this.fk(q);
    const l1 = this.l1;
    const lr = this.linkRadius;
    const invL1Sq = 1 / (l1 * l1);
    const l2Sq = this.l2 * this.l2;

    for (let i = 0; i < this.obstacles.length; i++) {
      const { cx, cy, r } = this.obstacles[i];
      const threshSq = (r + lr) * (r + lr);

      // Upper arm: origin (0,0) -> elbow
      let t1 = (cx * elbow[0] + cy * elbow[1]) * invL1Sq;
      if (t1 < 0) t1 = 0;
      else if (t1 > 1) t1 = 1;
      const dx1 = t1 * elbow[0] - cx;
      const dy1 = t1 * elbow[1] - cy;
      if (dx1 * dx1 + dy1 * dy1 <= threshSq) return true;

      // Forearm: elbow -> ee
      const abx = ee[0] - elbow[0];
      const aby = ee[1] - elbow[1];
      let t2 = ((cx - elbow[0]) * abx + (cy - elbow[1]) * aby) / l2Sq;
      if (t2 < 0) t2 = 0;
      else if (t2 > 1) t2 = 1;
      const dx2 = elbow[0] + t2 * abx - cx;
      const dy2 = elbow[1] + t2 * aby - cy;
      if (dx2 * dx2 + dy2 * dy2 <= threshSq) return true;
    }
    return false;
  }

  /**
   * Evaluate C-space occupancy over [-pi, pi]^2 on an n x n grid.
   * Row index corresponds to theta2, column index corresponds to theta1.
   */
  cspaceGrid(n = 160): CSpaceGrid {
    const min = -Math.PI;
    const max = Math.PI;
    const occupied = new Uint8Array(n * n);
    const step = (max - min) / (n - 1);

    const cosT1 = new Float64Array(n);
    const sinT1 = new Float64Array(n);
    const theta = new Float64Array(n);
    for (let i = 0; i < n; i++) {
      const a = min + i * step;
      theta[i] = a;
      cosT1[i] = Math.cos(a);
      sinT1[i] = Math.sin(a);
    }

    const obsCount = this.obstacles.length;
    const ocx = new Float64Array(obsCount);
    const ocy = new Float64Array(obsCount);
    const oThreshSq = new Float64Array(obsCount);
    for (let k = 0; k < obsCount; k++) {
      const obs = this.obstacles[k];
      ocx[k] = obs.cx;
      ocy[k] = obs.cy;
      const tr = obs.r + this.linkRadius;
      oThreshSq[k] = tr * tr;
    }

    const l1 = this.l1;
    const l2 = this.l2;
    const invL1Sq = 1 / (l1 * l1);
    const invL2Sq = 1 / (l2 * l2);

    // Compute per-theta1 upper-arm collision first so theta2 loop skips already-blocked columns.
    const upperBlocked = new Uint8Array(n);
    for (let c = 0; c < n; c++) {
      const ex = l1 * cosT1[c];
      const ey = l1 * sinT1[c];
      for (let k = 0; k < obsCount; k++) {
        let t = (ocx[k] * ex + ocy[k] * ey) * invL1Sq;
        if (t < 0) t = 0;
        else if (t > 1) t = 1;
        const dx = t * ex - ocx[k];
        const dy = t * ey - ocy[k];
        if (dx * dx + dy * dy <= oThreshSq[k]) {
          upperBlocked[c] = 1;
          break;
        }
      }
    }

    for (let r = 0; r < n; r++) {
      const t2 = theta[r];
      const cosT2 = Math.cos(t2);
      const sinT2 = Math.sin(t2);
      const rowOffset = r * n;
      for (let c = 0; c < n; c++) {
        if (upperBlocked[c]) {
          occupied[rowOffset + c] = 1;
          continue;
        }
        const ex = l1 * cosT1[c];
        const ey = l1 * sinT1[c];
        // cos(t1 + t2), sin(t1 + t2) via angle addition (avoids n^2 trig calls)
        const abx = l2 * (cosT1[c] * cosT2 - sinT1[c] * sinT2);
        const aby = l2 * (sinT1[c] * cosT2 + cosT1[c] * sinT2);
        for (let k = 0; k < obsCount; k++) {
          let t = ((ocx[k] - ex) * abx + (ocy[k] - ey) * aby) * invL2Sq;
          if (t < 0) t = 0;
          else if (t > 1) t = 1;
          const dx = ex + t * abx - ocx[k];
          const dy = ey + t * aby - ocy[k];
          if (dx * dx + dy * dy <= oThreshSq[k]) {
            occupied[rowOffset + c] = 1;
            break;
          }
        }
      }
    }

    return { n, min, max, occupied };
  }
}
