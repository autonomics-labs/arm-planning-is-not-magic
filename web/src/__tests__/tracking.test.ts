import { readFileSync } from "node:fs";
import { resolve } from "node:path";
import { fileURLToPath } from "node:url";
import { describe, expect, it } from "vitest";
import {
  DEMO_DAMPING,
  DEMO_OMEGA,
  JOINT1,
  controllerGains,
  delayError,
  gradient,
  interp,
  resample,
  runTracking,
  timeGrid,
} from "../core/tracking";

// Golden data from Python: demos/10_tracking_controller.py's own what_the_controller_receives() and simulate(),
// joint 1, in web/fixtures/tracking_controller.json, exported by `python tools/export_fixtures.py`.
const fixturePath = resolve(fileURLToPath(new URL(".", import.meta.url)), "../../fixtures/tracking_controller.json");
const fixture = JSON.parse(readFileSync(fixturePath, "utf8"));
const ref = fixture.reference;

describe("NumPy ports", () => {
  it("interp clamps outside xp and is linear inside, repeats in xp allowed", () => {
    expect([...interp([-1, 0, 0.5, 2, 3, 9], [0, 1, 2, 3, 3], [10, 20, 40, 70, 70])]).toEqual([10, 10, 15, 40, 70, 70]);
  });
  it("gradient: central inside, one-sided at the ends", () => {
    expect([...gradient([0, 1, 4, 9], 1)]).toEqual([1, 2, 4, 5]);
  });
  it("timeGrid ends exactly at the duration", () => {
    const t = timeGrid(ref.duration, ref.samples);
    expect(t.length).toBe(ref.samples);
    expect(t[t.length - 1]).toBe(ref.duration);
  });
  it("resample passes through every knot", () => {
    const q = resample(ref);
    ref.knot_index.forEach((i: number, k: number) => expect(q[i]).toBeCloseTo(ref.q[k], 12));
  });
});

describe("matches demo 10 (joint 1) in every golden case", () => {
  it("uses the demo's joint and gains", () => {
    expect(JOINT1).toEqual({ inertia: fixture.inertia, friction: fixture.friction });
    expect(controllerGains(0.1)).toEqual({ kp: (2 / 1.1) * 400, kd: (2 / 1.1) * 40, inertiaModel: 2 / 1.1 });
  });
  for (const c of fixture.cases) {
    const settings = {
      feedforward: c.feedforward, modelError: c.model_error, waypointDt: c.waypoint_dt, latency: c.latency,
      omega: c.omega, damping: c.damping,
    };
    it(`${c.name}: same error trace, max and RMS`, () => {
      const run = runTracking(ref, settings);
      ref.knot_index.forEach((i: number, k: number) => expect(run.errorDeg[i]).toBeCloseTo(c.error_deg_at_knots[k], 9));
      expect(run.maxErrorDeg).toBeCloseTo(c.max_error_deg, 9);
      expect(run.rmsErrorDeg).toBeCloseTo(c.rms_error_deg, 9);
      // ...and what the demo prints on its exact (TOPP-RA) reference, to the 0.01 deg the chapter quotes.
      expect(Math.abs(run.maxErrorDeg - c.demo_max_error_deg)).toBeLessThan(2e-3);
    });
  }
});

describe("chapter 10's lessons hold", () => {
  const base = { feedforward: true, modelError: 0.1, waypointDt: 0, latency: 0, omega: DEMO_OMEGA, damping: DEMO_DAMPING };
  const max = (changes: object) => runTracking(ref, { ...base, ...changes }).maxErrorDeg;

  it("feedforward does most of the work; a perfect model does better still", () => {
    expect(max({ feedforward: false })).toBeGreaterThan(10 * max({}));
    expect(max({ modelError: 0 })).toBeLessThan(max({}));
  });
  it("latency costs about peak speed x delay (the exercise's delay_error), whatever the gains", () => {
    const bound = (delayError(ref.peak_velocity, 0.03) * 180) / Math.PI;
    for (const omega of [10, 20, 40]) expect(Math.abs(max({ latency: 0.03, omega }) - bound) / bound).toBeLessThan(0.05);
  });
  it("sparser waypoints cut more of the curve", () => {
    expect(max({ waypointDt: 0.2 })).toBeGreaterThan(max({ waypointDt: 0.05 }));
  });
  it("higher feedback gain shrinks the error without feedforward", () => {
    expect(max({ feedforward: false, omega: 40 })).toBeLessThan(max({ feedforward: false, omega: 20 }));
  });
});
