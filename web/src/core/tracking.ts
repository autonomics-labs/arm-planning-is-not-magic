/**
 * A controller tracking a planned trajectory (chapter 10): demos/10_tracking_controller.py for one joint.
 *
 * The joint is a motor with inertia J and viscous friction b, J·q̈ = τ − b·q̇, driven at 1 kHz by
 *     τ = Kp·(q_ref − q) + Kd·(q̇_ref − q̇)   [+ J_model·q̈_ref + b·q̇_ref with feedforward]
 * The reference reaches it as the demo's flags say: maybe only every `waypointDt` seconds (straight lines in
 * between), maybe `latency` seconds late. Python stays the source of truth: web/fixtures/tracking_controller.json
 * holds the demo's own runs, and vitest checks this file against them. The NumPy calls the demo makes
 * (linspace, arange, interp, gradient) are ported one for one, so the numbers agree to rounding.
 */

/** Demo 10's controller period [s] and its joint 1 (the base): the joint with the largest error in every run. */
export const DT = 0.001;
export const JOINT1 = { inertia: 2.0, friction: 1.0 } as const;
/** Demo 10's feedback bandwidth [rad/s] and damping ratio (critically damped). */
export const DEMO_OMEGA = 20;
export const DEMO_DAMPING = 1;

/** The planned motion as the widget ships it: cubic Hermite knots (q, q̇) at some of the 1 kHz sample indices. */
export interface HermiteReference {
  duration: number;
  samples: number;
  knot_index: number[];
  q: number[];
  qd: number[];
}

/** np.linspace(0, duration, samples). */
export function timeGrid(duration: number, samples: number): Float64Array {
  const t = new Float64Array(samples);
  const step = duration / (samples - 1);
  for (let i = 0; i < samples; i++) t[i] = i * step;
  t[samples - 1] = duration;
  return t;
}

/** The reference at every sample: cubic Hermite between knots (tools/export_fixtures.py: hermite_resample). */
export function resample(ref: HermiteReference): Float64Array {
  const out = new Float64Array(ref.samples);
  const h = ref.duration / (ref.samples - 1);
  for (let k = 0; k + 1 < ref.knot_index.length; k++) {
    const i0 = ref.knot_index[k], i1 = ref.knot_index[k + 1];
    const span = (i1 - i0) * h;
    for (let i = i0; i <= i1; i++) {
      const u = (i - i0) / (i1 - i0);
      const u2 = u * u, u3 = u * u * u;
      out[i] = (2 * u3 - 3 * u2 + 1) * ref.q[k] + (u3 - 2 * u2 + u) * span * ref.qd[k]
        + (-2 * u3 + 3 * u2) * ref.q[k + 1] + (u3 - u2) * span * ref.qd[k + 1];
    }
  }
  return out;
}

/** np.interp(x, xp, fp): piecewise linear, clamped to fp's ends outside xp; xp ascending (repeats allowed). */
export function interp(x: ArrayLike<number>, xp: ArrayLike<number>, fp: ArrayLike<number>): Float64Array {
  const out = new Float64Array(x.length);
  const last = xp.length - 1;
  let j = 0;
  for (let i = 0; i < x.length; i++) {
    const xi = x[i];
    if (xi <= xp[0]) { out[i] = fp[0]; continue; }
    if (xi >= xp[last]) { out[i] = fp[last]; continue; }
    if (xi < xp[j]) j = 0; // x is not sorted: search from the start
    while (xp[j + 1] <= xi) j++; // xp[j] <= xi < xp[j + 1]
    const slope = (fp[j + 1] - fp[j]) / (xp[j + 1] - xp[j]);
    out[i] = slope * (xi - xp[j]) + fp[j];
  }
  return out;
}

/** np.gradient(f, dx): central differences inside, one-sided at the two ends. */
export function gradient(f: ArrayLike<number>, dx: number): Float64Array {
  const n = f.length, out = new Float64Array(n);
  for (let i = 1; i < n - 1; i++) out[i] = (f[i + 1] - f[i - 1]) / (2 * dx);
  out[0] = (f[1] - f[0]) / dx;
  out[n - 1] = (f[n - 1] - f[n - 2]) / dx;
  return out;
}

export interface Received {
  q: Float64Array;
  qd: Float64Array;
  qdd: Float64Array;
}

/**
 * The reference as the motor sees it (the demo's what_the_controller_receives): a waypoint only every
 * `waypointDt` seconds with straight lines in between (0 = every sample), `latency` seconds late (holding the
 * first value until then). Velocity and acceleration are differentiated from what arrives.
 */
export function whatTheControllerReceives(t: Float64Array, q: Float64Array, waypointDt: number, latency: number): Received {
  let qCmd: Float64Array = q;
  const tEnd = t[t.length - 1];
  if (waypointDt > 0) {
    const count = Math.ceil((tEnd + waypointDt) / waypointDt); // np.arange(0, tEnd + waypointDt, waypointDt)
    const tSparse = new Float64Array(count);
    for (let i = 0; i < count; i++) tSparse[i] = Math.min(i * waypointDt, tEnd);
    qCmd = interp(t, tSparse, interp(tSparse, t, q));
  }
  if (latency > 0) qCmd = interp(t.map((ti) => ti - latency), t, qCmd);
  const qd = gradient(qCmd, DT);
  return { q: qCmd, qd, qdd: gradient(qd, DT) };
}

export interface Gains {
  kp: number;
  kd: number;
  /** The inertia the controller believes the joint has (its feedforward uses it). */
  inertiaModel: number;
}

/**
 * The demo's gains: for a model `modelError` off (0.1 = the real joint is 10 % heavier than the model),
 * Kp = J_model·ω² and Kd = 2·ζ·ω·J_model, a feedback loop of bandwidth ω and damping ratio ζ (1 = critical).
 */
export function controllerGains(modelError: number, omega = DEMO_OMEGA, damping = DEMO_DAMPING, inertia = JOINT1.inertia): Gains {
  const inertiaModel = inertia / (1 + modelError);
  return { kp: inertiaModel * omega ** 2, kd: inertiaModel * 2 * damping * omega, inertiaModel };
}

/** Run the joint under the controller (semi-implicit Euler at DT, as the demo). Returns q at every sample. */
export function simulate(cmd: Received, gains: Gains, feedforward: boolean, joint = JOINT1): Float64Array {
  const { kp, kd, inertiaModel } = gains;
  const actual = new Float64Array(cmd.q.length);
  let q = cmd.q[0], qd = 0;
  for (let k = 0; k < cmd.q.length; k++) {
    actual[k] = q;
    let torque = kp * (cmd.q[k] - q) + kd * (cmd.qd[k] - qd);
    if (feedforward) torque += inertiaModel * cmd.qdd[k] + joint.friction * cmd.qd[k];
    const qdd = (torque - joint.friction * qd) / joint.inertia; // the real motor
    qd = qd + qdd * DT;
    q = q + qd * DT;
  }
  return actual;
}

/** |actual − plan| in degrees at every sample. */
export function trackingErrorDeg(actual: Float64Array, plan: Float64Array): Float64Array {
  return actual.map((a, i) => (Math.abs(a - plan[i]) * 180) / Math.PI);
}

/** Chapter 10's exercise, delay_error(): commands `latency` s late put the joint about peak speed × latency behind. */
export function delayError(peakVelocity: number, latency: number): number {
  return peakVelocity * latency;
}

export interface TrackingRun {
  t: Float64Array;
  plan: Float64Array;
  actual: Float64Array;
  errorDeg: Float64Array;
  maxErrorDeg: number;
  rmsErrorDeg: number;
}

export interface TrackingSettings {
  feedforward: boolean;
  modelError: number;
  waypointDt: number;
  latency: number;
  omega: number;
  damping: number;
}

/** One full run of demo 10 for joint 1 with these settings. About 2000 steps: well under a millisecond. */
export function runTracking(ref: HermiteReference, s: TrackingSettings, plan = resample(ref)): TrackingRun {
  const t = timeGrid(ref.duration, ref.samples);
  const received = whatTheControllerReceives(t, plan, s.waypointDt, s.latency);
  const actual = simulate(received, controllerGains(s.modelError, s.omega, s.damping), s.feedforward);
  const errorDeg = trackingErrorDeg(actual, plan);
  let max = 0, sumSq = 0;
  for (const e of errorDeg) {
    max = Math.max(max, e);
    sumSq += e * e;
  }
  return { t, plan, actual, errorDeg, maxErrorDeg: max, rmsErrorDeg: Math.sqrt(sumSq / errorDeg.length) };
}
