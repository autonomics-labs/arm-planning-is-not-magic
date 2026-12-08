/**
 * Time parameterization for the browser: TOPP on a grid (TOPP-RA's scheme) and a jerk-limited S-curve.
 *
 * Python stays the source of truth: web/fixtures/toppra.json holds the real toppra and Ruckig results
 * for the same path and limits, and vitest checks this file against them.
 *
 * The idea (docs/08_toppra.md): along a path q(s), joint velocity is q'(s)·ṡ and joint acceleration
 * is q'(s)·s̈ + q''(s)·ṡ². Writing x = ṡ² and u = s̈, every limit becomes a *linear* bound on u for
 * a given x, and x moves between gridpoints as x[i+1] = x[i] + 2·u·Δs. So:
 *   1. maximum velocity curve: the largest x at each gridpoint where some u is still allowed;
 *   2. backward pass: from rest at the end, the largest x[i] that can still brake into x[i+1]
 *      (TOPP-RA's "controllable sets");
 *   3. forward pass: from rest at the start, accelerate as hard as allowed without leaving them.
 */

export interface PathSample {
  q: number[];
  dq: number[]; // dq/ds
  ddq: number[]; // d²q/ds²
}

export interface GeometricPath {
  dof: number;
  sample(s: number): PathSample;
}

/** q(s) = [a0·s, a1·sin(πs)], s ∈ [0, 1]: a sweep with a bend in the middle (same as the Python fixture). */
export function arcPath2(a0 = 1.2, a1 = 0.6): GeometricPath {
  return {
    dof: 2,
    sample(s: number): PathSample {
      return {
        q: [a0 * s, a1 * Math.sin(Math.PI * s)],
        dq: [a0, a1 * Math.PI * Math.cos(Math.PI * s)],
        ddq: [0, -a1 * Math.PI * Math.PI * Math.sin(Math.PI * s)],
      };
    },
  };
}

/** The allowed interval [lo, hi] for u = s̈ at path speed x = ṡ², from |q'·u + q''·x| <= aMax. */
export function accelerationBounds(p: PathSample, x: number, aMax: number[]): [number, number] {
  let lo = -Infinity;
  let hi = Infinity;
  for (let j = 0; j < aMax.length; j++) {
    const c = p.dq[j];
    const d = p.ddq[j] * x;
    if (Math.abs(c) < 1e-12) {
      if (Math.abs(d) > aMax[j]) return [1, -1]; // this joint alone breaks its limit: empty
      continue;
    }
    const b1 = (-aMax[j] - d) / c;
    const b2 = (aMax[j] - d) / c;
    lo = Math.max(lo, Math.min(b1, b2));
    hi = Math.min(hi, Math.max(b1, b2));
  }
  return [lo, hi];
}

/** Largest x in [0, xHigh] for which `ok(x)` holds, assuming ok is true at 0 and monotone. */
function largestFeasible(xHigh: number, ok: (x: number) => boolean): number {
  if (ok(xHigh)) return xHigh;
  let lo = 0;
  let hi = xHigh;
  for (let k = 0; k < 60; k++) {
    const mid = 0.5 * (lo + hi);
    if (ok(mid)) lo = mid;
    else hi = mid;
  }
  return lo;
}

/** Maximum velocity curve at one gridpoint, as x = ṡ². */
export function maxVelocityCurve(p: PathSample, vMax: number[], aMax: number[]): number {
  let xVelocity = Infinity;
  for (let j = 0; j < vMax.length; j++) {
    if (Math.abs(p.dq[j]) > 1e-12) xVelocity = Math.min(xVelocity, (vMax[j] / p.dq[j]) ** 2);
  }
  const ceiling = Number.isFinite(xVelocity) ? xVelocity : 1e6;
  return largestFeasible(ceiling, (x) => {
    const [lo, hi] = accelerationBounds(p, x, aMax);
    return lo <= hi;
  });
}

export interface ToppSolution {
  s: number[];
  xMvc: number[]; // maximum velocity curve (x = ṡ²)
  xControllable: number[]; // backward pass: largest x that can still stop at the end
  sd: number[]; // time-optimal path speed ṡ
  sdd: number[]; // path acceleration s̈ on each interval (length N)
  t: number[]; // time at each gridpoint
  duration: number;
  /** Per gridpoint: "velocity" if the velocity limit is what caps the MVC there, else "acceleration". */
  binding: ("velocity" | "acceleration")[];
}

/** Time-optimal rest-to-rest timing of `path` on `intervals` uniform steps of s ∈ [0, 1]. */
export function solveTopp(path: GeometricPath, intervals: number, vMax: number[], aMax: number[]): ToppSolution {
  const n = intervals;
  const ds = 1 / n;
  const s = Array.from({ length: n + 1 }, (_, i) => i / n);
  const samples = s.map((si) => path.sample(si));

  const xMvc = samples.map((p) => maxVelocityCurve(p, vMax, aMax));
  const binding = samples.map((p, i) => {
    let xVelocity = Infinity;
    for (let j = 0; j < vMax.length; j++) {
      if (Math.abs(p.dq[j]) > 1e-12) xVelocity = Math.min(xVelocity, (vMax[j] / p.dq[j]) ** 2);
    }
    return xMvc[i] >= xVelocity * (1 - 1e-9) ? "velocity" : "acceleration";
  }) as ("velocity" | "acceleration")[];

  // Backward pass: the end is at rest; x[i] may be at most what can brake into xControllable[i+1].
  const xControllable = new Array<number>(n + 1).fill(0);
  for (let i = n - 1; i >= 0; i--) {
    xControllable[i] = largestFeasible(xMvc[i], (x) => {
      const [lo, hi] = accelerationBounds(samples[i], x, aMax);
      return lo <= hi && x + 2 * ds * lo <= xControllable[i + 1] + 1e-12;
    });
  }

  // Forward pass: start at rest, accelerate as hard as the limits and the backward pass allow.
  const x = new Array<number>(n + 1).fill(0);
  const sdd = new Array<number>(n).fill(0);
  for (let i = 0; i < n; i++) {
    const [, hi] = accelerationBounds(samples[i], x[i], aMax);
    x[i + 1] = Math.max(0, Math.min(xControllable[i + 1], x[i] + 2 * ds * hi));
    sdd[i] = (x[i + 1] - x[i]) / (2 * ds);
  }

  const sd = x.map((xi) => Math.sqrt(Math.max(xi, 0)));
  const t = [0];
  for (let i = 0; i < n; i++) t.push(t[i] + (2 * ds) / (sd[i] + sd[i + 1]));
  return { s, xMvc, xControllable, sd, sdd, t, duration: t[n], binding };
}

/** Joint velocities and accelerations of a TOPP solution at each gridpoint (accel uses the interval ahead). */
export function jointProfiles(path: GeometricPath, sol: ToppSolution): { qd: number[][]; qdd: number[][] } {
  const qd: number[][] = [];
  const qdd: number[][] = [];
  sol.s.forEach((si, i) => {
    const p = path.sample(si);
    const x = sol.sd[i] ** 2;
    const u = sol.sdd[Math.min(i, sol.sdd.length - 1)];
    qd.push(p.dq.map((c) => c * sol.sd[i]));
    qdd.push(p.dq.map((c, j) => c * u + p.ddq[j] * x));
  });
  return { qd, qdd };
}

/**
 * The motion a TOPP solution describes *between* its gridpoints (appendix A2). On interval i the path acceleration is
 * the constant s̈ = u[i] that interval's LP chose, so ṡ² = x[i] + 2·u[i]·(s − s[i]) and joint j accelerates at
 * q'_j(s)·u[i] + q''_j(s)·ṡ². The LPs only bound that at the gridpoints (collocation), so in a bend it can exceed
 * a_max in between: the fewer the gridpoints, the more. Each interval gets `perInterval` + 1 samples, both ends
 * included: s̈ changes at a gridpoint, so the acceleration jumps there and is sampled on both sides of it.
 */
export function accelerationBetweenGridpoints(
  path: GeometricPath, sol: ToppSolution, perInterval = 32,
): { t: number[]; qdd: number[][]; maxAtGridpoints: number; maxBetween: number } {
  const t: number[] = [];
  const qdd: number[][] = [];
  let maxAtGridpoints = 0;
  let maxBetween = 0;
  for (let i = 0; i < sol.sdd.length; i++) {
    const s0 = sol.s[i];
    const ds = sol.s[i + 1] - s0;
    const u = sol.sdd[i];
    const x0 = sol.sd[i] ** 2;
    for (let k = 0; k <= perInterval; k++) {
      const s = s0 + (k / perInterval) * ds;
      const x = Math.max(x0 + 2 * u * (s - s0), 0);
      const p = path.sample(s);
      const acc = p.dq.map((c, j) => c * u + p.ddq[j] * x);
      const worst = Math.max(...acc.map(Math.abs));
      maxBetween = Math.max(maxBetween, worst);
      qdd.push(acc);
      // Constant s̈ on the interval: the time to reach s is 2·(s − s0) / (ṡ0 + ṡ(s)).
      const sd = Math.sqrt(x);
      t.push(sol.t[i] + (sd + sol.sd[i] > 0 ? (2 * (s - s0)) / (sol.sd[i] + sd) : 0));
    }
    // The LP of interval i is solved at gridpoint i (collocation): that is where its bound holds.
    const p = path.sample(s0);
    maxAtGridpoints = Math.max(maxAtGridpoints, ...p.dq.map((c, j) => Math.abs(c * u + p.ddq[j] * x0)));
  }
  return { t, qdd, maxAtGridpoints, maxBetween };
}

// --- Jerk-limited S-curve (the Ruckig idea, for one axis, rest to rest) ------------------------

export interface SCurve {
  duration: number;
  /** Constant-jerk phases: jerk value and how long it lasts. */
  phases: { jerk: number; time: number }[];
  at(t: number): { p: number; v: number; a: number };
}

/**
 * Time-optimal rest-to-rest motion over `distance` with |v| <= vMax, |a| <= aMax, |jerk| <= jMax.
 * Seven phases: jerk up, hold a, jerk down, cruise, then the mirror image. Short moves drop the cruise,
 * shorter ones never reach aMax (Biagiotti & Melchiorri, "Trajectory Planning for Automatic Machines").
 */
export function scurve(distance: number, vMax: number, aMax: number, jMax: number): SCurve {
  // Accelerate to vMax: ramp time tj, total acceleration-phase time ta.
  let tj = vMax * jMax < aMax * aMax ? Math.sqrt(vMax / jMax) : aMax / jMax;
  let ta = vMax * jMax < aMax * aMax ? 2 * tj : tj + vMax / aMax;
  let tv = distance / vMax - ta; // cruise time if vMax is reached
  if (tv < 0) {
    // vMax not reached: no cruise. Does the acceleration still reach aMax?
    tv = 0;
    tj = aMax / jMax;
    ta = (tj + Math.sqrt(tj * tj + (4 * distance) / aMax)) / 2;
    if (ta < 2 * tj) {
      tj = Math.cbrt(distance / (2 * jMax));
      ta = 2 * tj;
    }
  }
  const hold = ta - 2 * tj;
  const phases = [
    { jerk: jMax, time: tj }, { jerk: 0, time: hold }, { jerk: -jMax, time: tj },
    { jerk: 0, time: tv },
    { jerk: -jMax, time: tj }, { jerk: 0, time: hold }, { jerk: jMax, time: tj },
  ];
  const duration = 2 * ta + tv;
  return {
    duration,
    phases,
    at(tQuery: number) {
      let p = 0;
      let v = 0;
      let a = 0;
      let remaining = Math.min(Math.max(tQuery, 0), duration);
      for (const { jerk, time } of phases) {
        const dt = Math.min(remaining, time);
        p += v * dt + (a * dt * dt) / 2 + (jerk * dt * dt * dt) / 6;
        v += a * dt + (jerk * dt * dt) / 2;
        a += jerk * dt;
        remaining -= dt;
        if (remaining <= 0) break;
      }
      return { p, v, a };
    },
  };
}

/** Rest-to-rest bang-coast-bang time with infinite jerk: what TOPP gives on a straight line. */
export function trapezoidDuration(distance: number, vMax: number, aMax: number): number {
  if (distance <= 0) return 0;
  const ramps = (vMax * vMax) / aMax;
  return distance <= ramps ? 2 * Math.sqrt(distance / aMax) : (2 * vMax) / aMax + (distance - ramps) / vMax;
}

/**
 * Chapter 07 section 5's "just scale the speed": the rest-to-rest cubic timing s = 3τ² − 2τ³ (τ = t/T) along a path,
 * stretched to the shortest T at which every joint keeps |q̇| <= vMax and |q̈| <= aMax. Same grid as the Python
 * fixture (tools/export_fixtures.py: uniform_scaling_duration).
 */
export function uniformScalingDuration(path: GeometricPath, vMax: number[], aMax: number[], samples = 4001): number {
  let worst = 0;
  for (let i = 0; i < samples; i++) {
    const tau = i / (samples - 1);
    const p = path.sample(3 * tau * tau - 2 * tau * tau * tau);
    const sd = 6 * tau - 6 * tau * tau, sdd = 6 - 12 * tau;
    for (let j = 0; j < path.dof; j++) {
      worst = Math.max(worst, Math.abs(p.dq[j] * sd) / vMax[j],
        Math.sqrt(Math.abs(p.ddq[j] * sd * sd + p.dq[j] * sdd) / aMax[j]));
    }
  }
  return worst;
}

/** Progress s along the path at time t under that cubic timing of duration T. */
export function cubicProgress(t: number, T: number): number {
  const tau = Math.min(Math.max(t / T, 0), 1);
  return 3 * tau * tau - 2 * tau * tau * tau;
}

/** One straight segment of a {@link ruckigWaypoints} timing. */
export interface RuckigSegment {
  start: number[];
  delta: number[];
  /** Progress runs from 0 to `span`, the segment's largest joint move [rad]. */
  span: number;
  t0: number;
  profile: SCurve;
}

/** A waypoint list timed as this repo's Ruckig wrapper does it, with joint states at any time. */
export interface RuckigTiming {
  duration: number;
  segments: RuckigSegment[];
  at(t: number): { q: number[]; qd: number[]; qdd: number[] };
}

/**
 * Time `waypoints` like parameterization/ruckig_parameterization.py: from rest to rest along each straight segment,
 * as one 1-DOF S-curve on the progress p ∈ [0, span] (span = the largest joint move), with each joint's limits scaled
 * by span / |Δq_i| and the tightest one winning. Joint i is then at start_i + (p / span) · Δq_i.
 */
export function ruckigWaypoints(waypoints: number[][], vMax: number[], aMax: number[], jMax: number[]): RuckigTiming {
  const segments: RuckigSegment[] = [];
  let t0 = 0;
  for (let k = 0; k + 1 < waypoints.length; k++) {
    const start = waypoints[k];
    const delta = waypoints[k + 1].map((q, i) => q - start[i]);
    const span = Math.max(...delta.map(Math.abs));
    if (span === 0) continue;
    const limit = (max: number[]) => Math.min(...delta.map((d, i) => (d !== 0 ? (max[i] * span) / Math.abs(d) : Infinity)));
    const profile = scurve(span, limit(vMax), limit(aMax), limit(jMax));
    segments.push({ start, delta, span, t0, profile });
    t0 += profile.duration;
  }
  const last = waypoints[waypoints.length - 1];
  return {
    duration: t0,
    segments,
    at(t: number) {
      const seg = [...segments].reverse().find((s) => t >= s.t0) ?? segments[0];
      if (!seg || t >= t0) return { q: [...last], qd: last.map(() => 0), qdd: last.map(() => 0) };
      const { p, v, a } = seg.profile.at(t - seg.t0);
      const share = (x: number) => seg.delta.map((d) => (x / seg.span) * d);
      return { q: seg.start.map((s, i) => s + share(p)[i]), qd: share(v), qdd: share(a) };
    },
  };
}
