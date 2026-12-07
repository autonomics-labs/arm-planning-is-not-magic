import { readFileSync } from "node:fs";
import { resolve } from "node:path";
import { fileURLToPath } from "node:url";
import { describe, expect, it } from "vitest";
import { arcPath2, jointProfiles, scurve, solveTopp, trapezoidDuration } from "../core/toppra";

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
