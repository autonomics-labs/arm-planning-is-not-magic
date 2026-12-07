import { readFileSync } from "node:fs";
import { resolve } from "node:path";
import { fileURLToPath } from "node:url";
import { describe, expect, it } from "vitest";
import {
  accelerationBetweenGridpoints, arcPath2, jointProfiles, scurve, solveTopp, trapezoidDuration,
} from "../core/toppra";

// Golden data from Python (real toppra + Ruckig): web/fixtures/toppra.json, exported by
// `python tools/export_fixtures.py` (CI fails if it drifts from the Python code).
const fixturePath = resolve(fileURLToPath(new URL(".", import.meta.url)), "../../fixtures/toppra.json");
const fixture = JSON.parse(readFileSync(fixturePath, "utf8"));

describe("TOPP on a grid matches toppra (TOPP-RA, collocation)", () => {
  const path = arcPath2(fixture.path.a0, fixture.path.a1);
  for (const c of fixture.topp_cases) {
    const label = `v_max=${c.v_max} a_max=${c.a_max}`;
    const sol = solveTopp(path, fixture.path.grid.intervals, c.v_max, c.a_max);

    it(`${label}: same duration`, () => {
      expect(sol.duration).toBeCloseTo(c.duration, 3);
    });
    it(`${label}: same maximum velocity curve`, () => {
      sol.xMvc.forEach((x, i) => expect(x).toBeCloseTo(c.x_mvc[i], 4));
    });
    it(`${label}: same controllable sets (backward pass)`, () => {
      sol.xControllable.forEach((x, i) => expect(x).toBeCloseTo(c.x_controllable_max[i], 4));
    });
    it(`${label}: same time-optimal path speed`, () => {
      sol.sd.forEach((sd, i) => expect(sd).toBeCloseTo(c.sd[i], 3));
    });
    it(`${label}: joint limits respected at every gridpoint`, () => {
      const { qd, qdd } = jointProfiles(path, sol);
      qd.flat().forEach((v, k) => expect(Math.abs(v)).toBeLessThanOrEqual(c.v_max[k % 2] * (1 + 1e-6)));
      qdd.flat().forEach((a, k) => expect(Math.abs(a)).toBeLessThanOrEqual(c.a_max[k % 2] * (1 + 1e-3)));
    });
  }
});

describe("appendix A2: coarse grids match toppra, and the limits hold only at the gridpoints", () => {
  const path = arcPath2(fixture.path.a0, fixture.path.a1);
  for (const c of fixture.grid_cases) {
    const sol = solveTopp(path, c.intervals, c.v_max, c.a_max);
    const between = accelerationBetweenGridpoints(path, sol);

    it(`${c.intervals} intervals: same duration, controllable sets and path speed as toppra`, () => {
      expect(sol.duration).toBeCloseTo(c.duration, 3);
      sol.xControllable.forEach((x, i) => expect(x).toBeCloseTo(c.x_controllable_max[i], 4));
      sol.sd.forEach((sd, i) => expect(sd).toBeCloseTo(c.sd[i], 3));
    });
    it(`${c.intervals} intervals: within a_max at the gridpoints, over it between them (as computed in Python)`, () => {
      expect(between.maxAtGridpoints).toBeCloseTo(c.max_acc_at_gridpoints, 3);
      expect(between.maxBetween).toBeCloseTo(c.max_acc_between, 3);
      expect(between.maxAtGridpoints).toBeLessThanOrEqual(c.a_max[0] * (1 + 1e-3));
      expect(between.maxBetween).toBeGreaterThan(c.a_max[0] * 1.2);
    });
  }

  it("the samples between gridpoints run through the solution's own gridpoints and times", () => {
    const sol = solveTopp(path, 8, [3, 3], [2, 2]);
    const between = accelerationBetweenGridpoints(path, sol, 4);
    expect(between.t.length).toBe(8 * 5);                                      // both ends of each interval
    const { qdd } = jointProfiles(path, sol);
    for (let i = 0; i < 8; i++) {
      expect(between.t[5 * i]).toBeCloseTo(sol.t[i], 9);                       // each interval starts at its gridpoint
      expect(between.t[5 * i + 4]).toBeCloseTo(sol.t[i + 1], 6);               // ṡ ≈ 0 at the stop: √ of rounding
      qdd[i].forEach((a, j) => expect(between.qdd[5 * i][j]).toBeCloseTo(a, 9)); // the LP's own (u, x) at gridpoint i
    }
    expect(between.maxAtGridpoints).toBeCloseTo(Math.max(...qdd.slice(0, 8).flat().map(Math.abs)), 9);
  });
});

describe("jerk-limited S-curve matches Ruckig", () => {
  for (const c of fixture.scurve_cases) {
    const label = `d=${c.distance} v=${c.v_max} a=${c.a_max} j=${c.j_max}`;
    const profile = scurve(c.distance, c.v_max, c.a_max, c.j_max);
    it(`${label}: same duration`, () => {
      expect(profile.duration).toBeCloseTo(c.duration, 4);
    });
    it(`${label}: same position, velocity and acceleration over time`, () => {
      for (const sample of c.samples) {
        const state = profile.at(sample.t);
        expect(state.p).toBeCloseTo(sample.p, 4);
        expect(state.v).toBeCloseTo(sample.v, 4);
        expect(state.a).toBeCloseTo(sample.a, 3);
      }
    });
  }

  it("infinite jerk gives back the trapezoid (what TOPP does on a straight line)", () => {
    expect(scurve(1.2, 1, 2, 1e9).duration).toBeCloseTo(trapezoidDuration(1.2, 1, 2), 5);
  });
});
