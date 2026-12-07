/**
 * Path smoothing pipeline in C-space: randomized shortcutting, B-spline fitting,
 * and collision/joint-limit re-validation with piecewise-linear fallback.
 *
 * Mirrors `core/path_smoothing.py` and matches `web/fixtures/smoothing.json`
 * exported from Python.
 */

import { CircleObstacle, Planar2LinkArm, Vec2 } from "./planar2link";
import { computePathLength, PlanarStateSpace, rrt } from "./planners";
import { mulberry32, Rng } from "./prng";

export interface SmoothingPreset {
  id: string;
  label: string;
  l1: number;
  l2: number;
  obstacles: CircleObstacle[];
  qStart: Vec2;
  qGoal: Vec2;
  rrtSeed: number;
  shortcutSeed: number;
  shortcutIterations: number;
  stepSize: number;
  splinePoints: number;
  rrtStepSize: number;
  rrtEdgeStep: number;
  rrtGoalBias: number;
  rrtMaxIters: number;
}

export const SMOOTHING_PRESETS: Record<string, SmoothingPreset> = {
  chapter06: {
    id: "chapter06",
    label: "Ch 06 two disks",
    l1: 1.0,
    l2: 0.8,
    obstacles: [
      { cx: 1.15, cy: 0.75, r: 0.28, label: "Obstacle 1" },
      { cx: -1.1, cy: 0.85, r: 0.28, label: "Obstacle 2" },
    ],
    qStart: [-0.5, 0.2],
    qGoal: [1.6, 0.2],
    rrtSeed: 1,
    shortcutSeed: 42,
    shortcutIterations: 0,
    stepSize: 0.05,
    splinePoints: 100,
    rrtStepSize: 0.35,
    rrtEdgeStep: 0.05,
    rrtGoalBias: 0.05,
    rrtMaxIters: 1500,
  },
  narrow_passage: {
    id: "narrow_passage",
    label: "Narrow passage (fallback)",
    l1: 1.0,
    l2: 0.8,
    obstacles: [
      { cx: 1.25, cy: 0.35, r: 0.28, label: "Upper disk" },
      { cx: 1.25, cy: -0.45, r: 0.28, label: "Lower disk" },
    ],
    qStart: [-0.8, 0.5],
    qGoal: [1.0, -0.6],
    rrtSeed: 7,
    shortcutSeed: 42,
    shortcutIterations: 5,
    stepSize: 0.05,
    splinePoints: 100,
    rrtStepSize: 0.35,
    rrtEdgeStep: 0.05,
    rrtGoalBias: 0.05,
    rrtMaxIters: 1500,
  },
};

export interface SmoothPathOptions {
  shortcutIterations?: number;
  splinePoints?: number;
  stepSize?: number;
  shortcutSeed?: number;
  lower?: Vec2;
  upper?: Vec2;
}

export interface SmoothPathResult {
  rawPath: Vec2[];
  shortcutPath: Vec2[];
  splinePath: Vec2[];
  finalPath: Vec2[];
  splineValid: boolean;
  usedFallback: boolean;
  fallbackValid: boolean;
  splineHits: Vec2[];
  lengths: {
    raw: number;
    shortcut: number;
    spline: number;
    final: number;
  };
  maxTurnDeg: {
    raw: number;
    shortcut: number;
    final: number;
  };
  collisionChecks: {
    shortcut: number;
    splineValidation: number;
    fallbackValidation: number;
    total: number;
  };
}

/** Remove consecutive duplicate waypoints, matching `_path_array` in `core/path_smoothing.py`. */
export function dedupePath(path: readonly Vec2[]): Vec2[] {
  if (path.length === 0) {
    throw new Error("Path must be nonempty");
  }
  const out: Vec2[] = [[path[0][0], path[0][1]]];
  for (let i = 1; i < path.length; i++) {
    const prev = out[out.length - 1];
    const curr = path[i];
    if (curr[0] !== prev[0] || curr[1] !== prev[1]) {
      out.push([curr[0], curr[1]]);
    }
  }
  return out;
}

/**
 * Check endpoints, then the uniform grid in midpoint-first LIFO order.
 * Matches `_is_path_clear` in `core/path_smoothing.py` bit-for-bit.
 */
export function isPathClearSegment(
  q1: Vec2,
  q2: Vec2,
  isInvalid: (q: Vec2) => boolean,
  stepSize = 0.05,
): boolean {
  if (!Number.isFinite(stepSize) || stepSize <= 0) {
    throw new Error("stepSize must be finite and > 0");
  }
  const dx = q2[0] - q1[0];
  const dy = q2[1] - q1[1];
  const dist = Math.sqrt(dx * dx + dy * dy);
  if (isInvalid(q1)) return false;
  if (dist === 0) return true;
  if (isInvalid(q2)) return false;

  const nSteps = Math.ceil(dist / stepSize);
  if (nSteps <= 1) return true;
  const pending: [number, number][] = [[1, nSteps - 1]];
  while (pending.length > 0) {
    const [left, right] = pending.pop()!;
    const mid = Math.floor((left + right) / 2);
    const alpha = mid / nSteps;
    if (isInvalid([q1[0] + alpha * dx, q1[1] + alpha * dy])) {
      return false;
    }
    if (mid < right) pending.push([mid + 1, right]);
    if (left < mid) pending.push([left, mid - 1]);
  }
  return true;
}

/** Validate every consecutive segment of a path at `stepSize` resolution. */
export function isPathClear(
  path: readonly Vec2[],
  isInvalid: (q: Vec2) => boolean,
  stepSize = 0.05,
): boolean {
  if (path.length === 0) return false;
  if (path.length === 1) return !isInvalid(path[0]);
  for (let i = 0; i < path.length - 1; i++) {
    if (!isPathClearSegment(path[i], path[i + 1], isInvalid, stepSize)) {
      return false;
    }
  }
  return true;
}

/**
 * Shortcut-based path smoothing. Randomly picks `(i, j)` and removes intermediate
 * waypoints whenever the straight segment `path[i] -> path[j]` is collision-free.
 */
export function shortcutSmoothing(
  path: readonly Vec2[],
  isInvalid: (q: Vec2) => boolean,
  maxIterations = 100,
  stepSize = 0.05,
  rng: Rng = mulberry32(42),
): Vec2[] {
  if (!Number.isFinite(stepSize) || stepSize <= 0) {
    throw new Error("stepSize must be finite and > 0");
  }
  if (path.length <= 2) {
    return path.map((q) => [q[0], q[1]]);
  }
  const smoothed: Vec2[] = path.map((q) => [q[0], q[1]]);
  for (let iter = 0; iter < maxIterations; iter++) {
    if (smoothed.length <= 2) break;
    const i = Math.floor(rng() * (smoothed.length - 2));
    const j = i + 2 + Math.floor(rng() * (smoothed.length - (i + 2)));
    if (isPathClearSegment(smoothed[i], smoothed[j], isInvalid, stepSize)) {
      smoothed.splice(i + 1, j - (i + 1));
    }
  }
  return smoothed;
}

/** Evaluate all B-spline basis functions N_{i, k}(x) of degree `k` on knot vector `knots`. */
function bsplineBasisRow(knots: Float64Array, nBasis: number, degree: number, x: number): Float64Array {
  const b = new Float64Array(nBasis);
  if (x >= knots[nBasis]) {
    b[nBasis - 1] = 1;
    return b;
  }
  for (let i = 0; i < nBasis; i++) {
    if (x >= knots[i] && x < knots[i + 1]) {
      b[i] = 1;
      break;
    }
  }
  for (let p = 1; p <= degree; p++) {
    for (let i = 0; i < nBasis; i++) {
      const leftDenom = knots[i + p] - knots[i];
      const rightDenom = knots[i + p + 1] - knots[i + 1];
      let val = 0;
      if (leftDenom > 0) {
        val += ((x - knots[i]) / leftDenom) * b[i];
      }
      if (rightDenom > 0 && i + 1 < nBasis) {
        val += ((knots[i + p + 1] - x) / rightDenom) * b[i + 1];
      }
      b[i] = val;
    }
  }
  return b;
}

/** Solve dense linear system A * x = rhs in place via Gaussian elimination with partial pivoting. */
function solveLinearSystem(matrix: Float64Array[], rhs: Float64Array): Float64Array {
  const n = rhs.length;
  const a = matrix.map((row) => new Float64Array(row));
  const b = new Float64Array(rhs);

  for (let col = 0; col < n; col++) {
    let pivotRow = col;
    let maxAbs = Math.abs(a[col][col]);
    for (let r = col + 1; r < n; r++) {
      const v = Math.abs(a[r][col]);
      if (v > maxAbs) {
        maxAbs = v;
        pivotRow = r;
      }
    }
    if (pivotRow !== col) {
      const tmpRow = a[col];
      a[col] = a[pivotRow];
      a[pivotRow] = tmpRow;
      const tmpVal = b[col];
      b[col] = b[pivotRow];
      b[pivotRow] = tmpVal;
    }
    const diag = a[col][col];
    if (Math.abs(diag) < 1e-14) {
      throw new Error("Singular collocation matrix in B-spline interpolation");
    }
    for (let r = col + 1; r < n; r++) {
      const factor = a[r][col] / diag;
      if (factor === 0) continue;
      for (let c = col; c < n; c++) {
        a[r][c] -= factor * a[col][c];
      }
      b[r] -= factor * b[col];
    }
  }

  const sol = new Float64Array(n);
  for (let r = n - 1; r >= 0; r--) {
    let sum = b[r];
    for (let c = r + 1; c < n; c++) {
      sum -= a[r][c] * sol[c];
    }
    sol[r] = sum / a[r][r];
  }
  return sol;
}

/**
 * Fit an interpolating B-spline (not-a-knot cubic for n >= 4, quadratic for n == 3,
 * linear interpolation for n <= 2) parameterized by cumulative chord length.
 * Matches `spline_smoothing(..., smoothing_factor=0.0)` in `core/path_smoothing.py`.
 */
export function splineSmoothing(path: readonly Vec2[], numPoints = 100): Vec2[] {
  if (!Number.isInteger(numPoints) || numPoints < 2) {
    throw new Error("numPoints must be an integer >= 2");
  }
  const clean = dedupePath(path);
  const n = clean.length;

  if (n === 1) {
    return Array.from({ length: numPoints }, () => [clean[0][0], clean[0][1]] as Vec2);
  }
  if (n === 2) {
    const out: Vec2[] = [];
    for (let i = 0; i < numPoints; i++) {
      const t = i / (numPoints - 1);
      out.push([
        clean[0][0] + t * (clean[1][0] - clean[0][0]),
        clean[0][1] + t * (clean[1][1] - clean[0][1]),
      ]);
    }
    return out;
  }

  const distances = new Float64Array(n);
  for (let i = 1; i < n; i++) {
    distances[i] =
      distances[i - 1] + Math.hypot(clean[i][0] - clean[i - 1][0], clean[i][1] - clean[i - 1][1]);
  }
  const totalDist = distances[n - 1];
  const tOrig = new Float64Array(n);
  for (let i = 0; i < n; i++) {
    tOrig[i] = totalDist > 0 ? distances[i] / totalDist : i / (n - 1);
  }

  const degree = Math.min(3, n - 1);
  const knots = new Float64Array(n + degree + 1);
  let kIdx = 0;
  for (let r = 0; r <= degree; r++) knots[kIdx++] = tOrig[0];
  if (degree === 3) {
    for (let i = 2; i < n - 2; i++) knots[kIdx++] = tOrig[i];
  }
  for (let r = 0; r <= degree; r++) knots[kIdx++] = tOrig[n - 1];

  const collocation: Float64Array[] = [];
  for (let r = 0; r < n; r++) {
    collocation.push(bsplineBasisRow(knots, n, degree, tOrig[r]));
  }

  const y0 = new Float64Array(n);
  const y1 = new Float64Array(n);
  for (let i = 0; i < n; i++) {
    y0[i] = clean[i][0];
    y1[i] = clean[i][1];
  }
  const c0 = solveLinearSystem(collocation, y0);
  const c1 = solveLinearSystem(collocation, y1);

  const out: Vec2[] = [];
  for (let m = 0; m < numPoints; m++) {
    const u = m / (numPoints - 1);
    const basis = bsplineBasisRow(knots, n, degree, u);
    let q0 = 0;
    let q1 = 0;
    for (let i = 0; i < n; i++) {
      q0 += c0[i] * basis[i];
      q1 += c1[i] * basis[i];
    }
    out.push([q0, q1]);
  }
  out[0] = [clean[0][0], clean[0][1]];
  out[numPoints - 1] = [clean[n - 1][0], clean[n - 1][1]];
  return out;
}

/**
 * Resample a piecewise-linear path densely while preserving every corner waypoint.
 * Matches the fallback construction in `_fix_collisions` in `core/path_smoothing.py`.
 */
export function resamplePolylineFallback(
  originalPath: readonly Vec2[],
  splineCount: number,
  stepSize = 0.05,
): Vec2[] {
  const points = dedupePath(originalPath);
  if (points.length === 1) {
    return Array.from({ length: splineCount }, () => [points[0][0], points[0][1]] as Vec2);
  }
  const segLens: number[] = [];
  let totalLen = 0;
  for (let i = 0; i < points.length - 1; i++) {
    const dx = points[i + 1][0] - points[i][0];
    const dy = points[i + 1][1] - points[i][1];
    const len = Math.sqrt(dx * dx + dy * dy);
    segLens.push(len);
    totalLen += len;
  }
  const spacing = Math.min(stepSize, totalLen / Math.max(1, splineCount - 1));
  const out: Vec2[] = [[points[0][0], points[0][1]]];
  for (let i = 0; i < points.length - 1; i++) {
    const a = points[i];
    const b = points[i + 1];
    const nSteps = Math.max(1, Math.ceil(segLens[i] / spacing));
    const step0 = (b[0] - a[0]) / nSteps;
    const step1 = (b[1] - a[1]) / nSteps;
    for (let s = 1; s <= nSteps; s++) {
      if (s === nSteps) {
        out.push([b[0], b[1]]);
      } else {
        out.push([a[0] + s * step0, a[1] + s * step1]);
      }
    }
  }
  return out;
}

/** Maximum turning angle in degrees across consecutive segments of a polyline. */
export function maxTurningAngleDeg(path: readonly Vec2[]): number {
  if (path.length < 3) return 0;
  let maxDeg = 0;
  for (let i = 0; i < path.length - 2; i++) {
    const ax = path[i + 1][0] - path[i][0];
    const ay = path[i + 1][1] - path[i][1];
    const bx = path[i + 2][0] - path[i + 1][0];
    const by = path[i + 2][1] - path[i + 1][1];
    const na = Math.hypot(ax, ay);
    const nb = Math.hypot(bx, by);
    if (na < 1e-12 || nb < 1e-12) continue;
    const dot = Math.max(-1, Math.min(1, (ax * bx + ay * by) / (na * nb)));
    const deg = (Math.acos(dot) * 180) / Math.PI;
    if (deg > maxDeg) maxDeg = deg;
  }
  return maxDeg;
}

/** Run the full smoothing pipeline with exact collision-check counting and fallback diagnostics. */
export function smoothPath(
  path: readonly Vec2[],
  arm: Planar2LinkArm,
  options: SmoothPathOptions = {},
): SmoothPathResult {
  const shortcutIterations = options.shortcutIterations ?? 50;
  const splinePoints = options.splinePoints ?? 100;
  const stepSize = options.stepSize ?? 0.05;
  const shortcutSeed = options.shortcutSeed ?? 42;
  const lower = options.lower ?? [-Math.PI, -Math.PI];
  const upper = options.upper ?? [Math.PI, Math.PI];

  if (!Number.isFinite(stepSize) || stepSize <= 0) {
    throw new Error("stepSize must be finite and > 0");
  }

  const rawPath = dedupePath(path);
  let checks = 0;
  const isInvalid = (q: Vec2): boolean => {
    if (q[0] < lower[0] || q[0] > upper[0] || q[1] < lower[1] || q[1] > upper[1]) {
      return true;
    }
    checks += 1;
    return arm.inCollision(q);
  };

  const shortcutPath =
    shortcutIterations > 0
      ? shortcutSmoothing(rawPath, isInvalid, shortcutIterations, stepSize, mulberry32(shortcutSeed))
      : rawPath.map((q) => [q[0], q[1]] as Vec2);
  const shortcutChecks = checks;

  const splinePath = splineSmoothing(shortcutPath, splinePoints);

  checks = 0;
  const splineValid = isPathClear(splinePath, isInvalid, stepSize);
  const splineValChecks = checks;

  let finalPath: Vec2[];
  let fallbackValChecks = 0;
  let fallbackValid = true;
  if (splineValid) {
    finalPath = splinePath;
  } else {
    finalPath = resamplePolylineFallback(shortcutPath, splinePath.length, stepSize);
    checks = 0;
    fallbackValid = isPathClear(finalPath, isInvalid, stepSize);
    fallbackValChecks = checks;
  }

  // Diagnostic hits on the rejected spline so the UI can highlight overshoot into C_obs / limits.
  const splineHits: Vec2[] = [];
  if (!splineValid) {
    for (const q of splinePath) {
      if (
        q[0] < lower[0] ||
        q[0] > upper[0] ||
        q[1] < lower[1] ||
        q[1] > upper[1] ||
        arm.inCollision(q)
      ) {
        splineHits.push(q);
      }
    }
  }

  return {
    rawPath,
    shortcutPath,
    splinePath,
    finalPath,
    splineValid,
    usedFallback: !splineValid,
    fallbackValid,
    splineHits,
    lengths: {
      raw: computePathLength(rawPath),
      shortcut: computePathLength(shortcutPath),
      spline: computePathLength(splinePath),
      final: computePathLength(finalPath),
    },
    maxTurnDeg: {
      raw: maxTurningAngleDeg(rawPath),
      shortcut: maxTurningAngleDeg(shortcutPath),
      final: maxTurningAngleDeg(finalPath),
    },
    collisionChecks: {
      shortcut: shortcutChecks,
      splineValidation: splineValChecks,
      fallbackValidation: fallbackValChecks,
      total: shortcutChecks + splineValChecks + fallbackValChecks,
    },
  };
}

/** Generate a seeded jagged RRT path for a preset or custom 2-link scene. */
export function planJaggedRrt(
  arm: Planar2LinkArm,
  qStart: Vec2,
  qGoal: Vec2,
  opts: {
    stepSize?: number;
    edgeStep?: number;
    goalBias?: number;
    maxIters?: number;
    seed?: number;
  } = {},
): Vec2[] | null {
  const space = new PlanarStateSpace(arm);
  const res = rrt(space, qStart, qGoal, {
    stepSize: opts.stepSize ?? 0.35,
    edgeStep: opts.edgeStep ?? 0.05,
    goalBias: opts.goalBias ?? 0.05,
    maxIters: opts.maxIters ?? 1500,
    seed: opts.seed ?? 1,
    recordEvents: false,
  });
  return res.path;
}
