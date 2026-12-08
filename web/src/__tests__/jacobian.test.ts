// @vitest-environment jsdom
// <jacobian-ellipse> and its core (web/src/core/jacobian.ts) against golden data from Python:
// web/fixtures/jacobian_2link.json, exported by tools/export_fixtures.py from the real UR5 URDF chain (chapter 02's
// geometric Jacobian, z_i x (p - o_i)) and NumPy's SVD / solve. The URDF writes the shoulder pitch as 1.5707963, so
// the real elbow plane is tilted by 2.7e-8 rad against this exact planar model: J and the DLS joint velocities agree
// to about 2e-8 (checked to 1e-7); the singular values, which a rotation can't change, to rounding.
import { readFileSync } from "node:fs";
import { resolve } from "node:path";
import { afterAll, beforeAll, describe, expect, it, onTestFinished, vi } from "vitest";
import { Mat2, UR5_ELBOW_PLANE, dlsJointVelocity, jacobian2, manipulability, velocityEllipse } from "../core/jacobian";
import type { JacobianEllipseElement } from "../widgets/jacobian-ellipse";

interface Case {
  q: [number, number];
  J: Mat2;
  s: [number, number];
  u1_angle_mod_pi: number;
  w: number;
  v: [number, number];
  dls: Record<string, [number, number]>;
}
const fixture = JSON.parse(readFileSync(resolve(__dirname, "../../fixtures/jacobian_2link.json"), "utf8")) as {
  l1: number;
  l2: number;
  cases: Case[];
};
const { l1, l2 } = UR5_ELBOW_PLANE;

describe("jacobian core matches the URDF chain and NumPy", () => {
  it("uses the fixture's link lengths", () => {
    expect([fixture.l1, fixture.l2]).toEqual([l1, l2]);
  });

  it.each(fixture.cases.map((c) => [c.q.map((x) => x.toFixed(3)).join(", "), c] as const))("q = (%s)", (_, c) => {
    const J = jacobian2(l1, l2, c.q[0], c.q[1]);
    J.flat().forEach((x, i) => expect(x).toBeCloseTo(c.J.flat()[i], 7));
    const e = velocityEllipse(J);
    expect(e.s1).toBeCloseTo(c.s[0], 12);
    // At an exact singularity NumPy's SVD (LAPACK) is accurate to ~1e-9 absolute, the closed form to ~1e-16:
    // both are zero, so the small axis and w are compared to 8 decimals.
    expect(e.s2).toBeCloseTo(c.s[1], 8);
    if (c.s[0] - c.s[1] > 1e-6) expect(Math.abs(Math.sin(e.angle - c.u1_angle_mod_pi))).toBeLessThan(1e-7);
    expect(manipulability(J)).toBeCloseTo(c.w, 8);
    for (const [lambda, qd] of Object.entries(c.dls)) {
      const ours = dlsJointVelocity(J, c.v, Number(lambda));
      expect(ours[0]).toBeCloseTo(qd[0], 7);
      expect(ours[1]).toBeCloseTo(qd[1], 7);
    }
  });

  it("matches the chapter's identities: w = l1 l2 |sin q2|, and damping bounds the joint speed by |v| / (2 lambda)", () => {
    for (const q2 of [-2, -0.5, 0.3, 1.2, 3]) {
      expect(manipulability(jacobian2(l1, l2, 0.4, q2))).toBeCloseTo(l1 * l2 * Math.abs(Math.sin(q2)), 12);
    }
    const straight = jacobian2(l1, l2, 0.4, 0); // the elbow singularity
    expect(velocityEllipse(straight).s2).toBeLessThan(1e-12);
    const out: [number, number] = [0.1 * Math.cos(0.4), 0.1 * Math.sin(0.4)];
    expect(Math.hypot(...dlsJointVelocity(straight, out, 0.05))).toBeLessThanOrEqual(0.1 / (2 * 0.05) + 1e-12);
    // The plain inverse has no finite answer there (rounding must not make it look like ~0).
    expect(dlsJointVelocity(straight, out, 0)).toEqual([Infinity, Infinity]);
  });
});

describe("<jacobian-ellipse>", () => {
  beforeAll(async () => {
    vi.spyOn(HTMLCanvasElement.prototype, "getContext").mockImplementation(() => null);
    (await import("../widgets/jacobian-ellipse")).registerJacobianEllipse();
  });
  afterAll(() => {
    document.body.innerHTML = "";
    vi.restoreAllMocks();
  });

  it("reads its data-* attributes, flags the singularity, and follows the sliders", async () => {
    vi.useFakeTimers();
    document.body.innerHTML = `<jacobian-ellipse data-q1="0.4" data-q2="0.02" data-lambda="0.05"></jacobian-ellipse>`;
    const el = document.querySelector("jacobian-ellipse") as JacobianEllipseElement;
    const state = el.getState();
    expect(state.q2).toBeCloseTo(0.02);
    expect(state.near).toBe(true);
    expect(state.plainSpeed).toBeGreaterThan(3.15); // more than a UR5 joint can do
    expect(state.dlsSpeed).toBeLessThan(1.01);
    expect(state.dlsToolFraction).toBeGreaterThan(0);
    expect(state.dlsToolFraction).toBeLessThan(0.2); // damping gives up most of the lost direction

    const root = el.shadowRoot!;
    const slider = root.getElementById("q2-slider") as HTMLInputElement;
    slider.value = "1.5";
    slider.dispatchEvent(new Event("input"));
    expect(el.getState().near).toBe(false);
    vi.advanceTimersByTime(600);
    expect(root.getElementById("announce")!.textContent).toBe("Away from the singularity");
    vi.useRealTimers();
  });

  it("says what raising the damping gives up, once the slider settles (#160)", () => {
    vi.useFakeTimers();
    onTestFinished(() => {   // even when a check fails
      vi.useRealTimers();
    });
    document.body.innerHTML = `<jacobian-ellipse data-q1="0.4" data-q2="0.02" data-lambda="0.05"></jacobian-ellipse>`;
    const root = document.querySelector("jacobian-ellipse")!.shadowRoot!;
    const lambda = root.getElementById("lambda-slider") as HTMLInputElement;
    lambda.value = "0.1";
    lambda.dispatchEvent(new Event("input"));
    vi.advanceTimersByTime(600);
    expect(root.getElementById("announce")!.textContent).toMatch(
      /^Damping 0\.100 metres: for 0\.1 m\/s straight out, the joints need [\d.]+ rad\/s, and the tool moves at \d+ % of the asked speed\.$/,
    );
    const q2 = root.getElementById("q2-slider") as HTMLInputElement;
    q2.value = "1.5";
    q2.dispatchEvent(new Event("input"));
    lambda.value = "0.15";
    lambda.dispatchEvent(new Event("input"));
    vi.advanceTimersByTime(600);
    expect(root.getElementById("announce")!.textContent).toMatch(/^Damping 0\.150 metres: .*; the plain inverse needs [\d.]+ rad\/s\.$/);
    vi.useRealTimers();
  });

  it("is labelled for screen readers: a named region, described plots, labelled sliders, a polite live region", () => {
    document.body.innerHTML = `<jacobian-ellipse></jacobian-ellipse>`;
    const root = document.querySelector("jacobian-ellipse")!.shadowRoot!;
    expect(root.querySelector('[role="region"]')!.getAttribute("aria-label")).toMatch(/Jacobian/);
    for (const canvas of root.querySelectorAll("canvas")) {
      expect(canvas.getAttribute("role")).toBe("img");
      expect(canvas.getAttribute("aria-label")).toBeTruthy();
    }
    const sliders = root.querySelectorAll('input[type="range"]');
    expect(sliders.length).toBe(3);
    sliders.forEach((s) => expect(s.getAttribute("aria-label")).toMatch(/ in (rad|m)$/));
    expect(root.getElementById("announce")!.getAttribute("aria-live")).toBe("polite");
    expect(root.innerHTML).not.toContain(":host-context"); // Chromium-only; dark mode comes from followPageScheme
  });
});
