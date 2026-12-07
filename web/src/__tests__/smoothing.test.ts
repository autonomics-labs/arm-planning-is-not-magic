// @vitest-environment jsdom
import { existsSync, readFileSync } from "node:fs";
import { resolve } from "node:path";
import { afterAll, beforeAll, describe, expect, it, vi } from "vitest";
import { Planar2LinkArm, Vec2 } from "../core/planar2link";
import { planJaggedRrt, SMOOTHING_PRESETS, smoothPath } from "../core/smoothing";
import { PathSmoothingElement, registerPathSmoothing } from "../widgets/path-smoothing";

const fixturePath =
  [
    resolve(process.cwd(), "fixtures/smoothing.json"),
    resolve(process.cwd(), "web/fixtures/smoothing.json"),
  ].find((p) => existsSync(p)) ?? resolve(process.cwd(), "fixtures/smoothing.json");

interface SmoothingCase {
  name: string;
  scene: string;
  rrt_seed: number;
  shortcut_seed: number;
  rrt_params: { step_size: number; edge_step: number; goal_bias: number; max_iters: number };
  shortcut_iterations: number;
  step_size: number;
  spline_points: number;
  raw_path: Vec2[];
  raw_waypoints: number;
  raw_length: number;
  shortcut_path: Vec2[];
  shortcut_waypoints: number;
  shortcut_length: number;
  spline_path: Vec2[];
  spline_valid: boolean;
  used_fallback: boolean;
  final_path: Vec2[];
  final_points: number;
  final_length: number;
  collision_checks: {
    shortcut: number;
    spline_validation: number;
    fallback_validation: number;
    total: number;
  };
}

interface SmoothingFixture {
  schema_version: number;
  l1: number;
  l2: number;
  lower: Vec2;
  upper: Vec2;
  scenes: Record<
    string,
    {
      obstacles: { cx: number; cy: number; radius: number }[];
      q_start: Vec2;
      q_goal: Vec2;
    }
  >;
  cases: SmoothingCase[];
}

const fixture = JSON.parse(readFileSync(fixturePath, "utf-8")) as SmoothingFixture;

const noop = () => {};
const mockCtx = {
  clearRect: noop,
  fillRect: noop,
  strokeRect: noop,
  beginPath: noop,
  closePath: noop,
  moveTo: noop,
  lineTo: noop,
  arc: noop,
  stroke: noop,
  fill: noop,
  save: noop,
  restore: noop,
  setLineDash: noop,
  setTransform: noop,
  fillText: noop,
  drawImage: noop,
  createImageData: (w: number, h: number) => ({
    width: w,
    height: h,
    data: new Uint8ClampedArray(w * h * 4),
  }),
  putImageData: noop,
};

beforeAll(() => {
  vi.spyOn(HTMLCanvasElement.prototype, "getContext").mockImplementation(() => mockCtx as never);
});

afterAll(() => {
  document.body.innerHTML = "";
  vi.restoreAllMocks();
});

describe("smoothing core parity with Python golden fixture", () => {
  for (const c of fixture.cases) {
    it(`matches Python ${c.name} (used_fallback=${c.used_fallback})`, () => {
      const sc = fixture.scenes[c.scene];
      const arm = new Planar2LinkArm(
        fixture.l1,
        fixture.l2,
        sc.obstacles.map((o) => ({ cx: o.cx, cy: o.cy, r: o.radius })),
      );

      let raw: Vec2[];
      if (c.name === "direct_2wp_linear") {
        raw = c.raw_path;
      } else {
        const planned = planJaggedRrt(arm, sc.q_start, sc.q_goal, {
          stepSize: c.rrt_params.step_size,
          edgeStep: c.rrt_params.edge_step,
          goalBias: c.rrt_params.goal_bias,
          maxIters: c.rrt_params.max_iters,
          seed: c.rrt_seed,
        });
        expect(planned).not.toBeNull();
        raw = planned!;
      }

      expect(raw.length).toBe(c.raw_waypoints);
      for (let i = 0; i < raw.length; i++) {
        expect(raw[i][0]).toBeCloseTo(c.raw_path[i][0], 11);
        expect(raw[i][1]).toBeCloseTo(c.raw_path[i][1], 11);
      }

      const res = smoothPath(raw, arm, {
        shortcutIterations: c.shortcut_iterations,
        splinePoints: c.spline_points,
        stepSize: c.step_size,
        shortcutSeed: c.shortcut_seed,
        lower: fixture.lower,
        upper: fixture.upper,
      });

      expect(res.shortcutPath.length).toBe(c.shortcut_waypoints);
      for (let i = 0; i < res.shortcutPath.length; i++) {
        expect(res.shortcutPath[i][0]).toBeCloseTo(c.shortcut_path[i][0], 11);
        expect(res.shortcutPath[i][1]).toBeCloseTo(c.shortcut_path[i][1], 11);
      }

      expect(res.splinePath.length).toBe(c.spline_path.length);
      for (let i = 0; i < res.splinePath.length; i++) {
        expect(res.splinePath[i][0]).toBeCloseTo(c.spline_path[i][0], 9);
        expect(res.splinePath[i][1]).toBeCloseTo(c.spline_path[i][1], 9);
      }

      expect(res.splineValid).toBe(c.spline_valid);
      expect(res.usedFallback).toBe(c.used_fallback);
      expect(res.finalPath.length).toBe(c.final_points);
      for (let i = 0; i < res.finalPath.length; i++) {
        expect(res.finalPath[i][0]).toBeCloseTo(c.final_path[i][0], 9);
        expect(res.finalPath[i][1]).toBeCloseTo(c.final_path[i][1], 9);
      }

      expect(res.lengths.raw).toBeCloseTo(c.raw_length, 9);
      expect(res.lengths.shortcut).toBeCloseTo(c.shortcut_length, 9);
      expect(res.lengths.final).toBeCloseTo(c.final_length, 8);

      expect(res.collisionChecks.shortcut).toBe(c.collision_checks.shortcut);
      expect(res.collisionChecks.splineValidation).toBe(c.collision_checks.spline_validation);
      expect(res.collisionChecks.fallbackValidation).toBe(c.collision_checks.fallback_validation);
      expect(res.collisionChecks.total).toBe(c.collision_checks.total);
    });
  }
});

describe("capped RRT used while dragging an obstacle", () => {
  it("returns the full search's path whenever it finds one, and null otherwise", () => {
    // The widget re-plans mid-drag with maxIters = 600 and runs the full 1500 on release. Seeded, so a capped run
    // that succeeds must be bit-identical to the full run. Sweep obstacle 1 over the workspace to check it.
    let found = 0;
    for (const p of Object.values(SMOOTHING_PRESETS)) {
      for (let x = -1.6; x <= 1.6; x += 0.4) {
        for (let y = -1.6; y <= 1.6; y += 0.4) {
          const obstacles = p.obstacles.map((o, i) => (i === 0 ? { ...o, cx: x, cy: y } : { ...o }));
          const arm = new Planar2LinkArm(p.l1, p.l2, obstacles);
          const opts = { stepSize: p.rrtStepSize, edgeStep: p.rrtEdgeStep, goalBias: p.rrtGoalBias, seed: p.rrtSeed };
          const full = planJaggedRrt(arm, p.qStart, p.qGoal, { ...opts, maxIters: p.rrtMaxIters });
          const capped = planJaggedRrt(arm, p.qStart, p.qGoal, { ...opts, maxIters: 600 });
          if (capped === null) continue;
          expect(capped).toEqual(full);
          found++;
        }
      }
    }
    expect(found).toBeGreaterThan(50);
  });
});

describe("<path-smoothing> web component", () => {
  it("upgrades cleanly, highlights fallback at 0 iterations, and switches to valid spline as iterations increase", () => {
    registerPathSmoothing();
    expect(customElements.get("path-smoothing")).toBe(PathSmoothingElement);

    document.body.innerHTML = `
      <path-smoothing data-preset="chapter06" data-shortcut-iterations="0">
        <img src="figures/06_path_smoothing.png" alt="Fallback">
      </path-smoothing>
    `;

    const el = document.querySelector("path-smoothing") as PathSmoothingElement;
    expect(el.shadowRoot).not.toBeNull();
    expect(el.shadowRoot!.querySelector("slot")).toBeNull();

    const s0 = el.getState();
    expect(s0.preset).toBe("chapter06");
    expect(s0.shortcutIterations).toBe(0);
    expect(s0.result).not.toBeNull();
    expect(s0.result!.usedFallback).toBe(true);
    expect(s0.result!.splineHits.length).toBeGreaterThan(0);

    const badge = el.shadowRoot!.getElementById("status-badge") as HTMLElement;
    expect(badge.textContent).toContain("POLYLINE FALLBACK");

    const readout = el.shadowRoot!.getElementById("readout") as HTMLElement;
    expect(readout.textContent).toContain("Collision checks");

    // Drag shortcut-iterations slider to 20 -> fewer waypoints, shorter path, valid spline
    const slider = el.shadowRoot!.getElementById("iters-slider") as HTMLInputElement;
    slider.value = "20";
    slider.dispatchEvent(new Event("input"));

    const s20 = el.getState();
    expect(s20.shortcutIterations).toBe(20);
    expect(s20.result!.usedFallback).toBe(false);
    expect(s20.result!.shortcutPath.length).toBeLessThan(s0.result!.rawPath.length);
    expect(s20.result!.lengths.final).toBeLessThan(s0.result!.lengths.raw);
    expect(s20.result!.collisionChecks.shortcut).toBeGreaterThan(0);
    expect(badge.textContent).toContain("SPLINE VALID");

    // Switch preset to narrow_passage -> starts in fallback at 5 iterations, recovers at 20
    const select = el.shadowRoot!.getElementById("preset-select") as HTMLSelectElement;
    select.value = "narrow_passage";
    select.dispatchEvent(new Event("change"));
    const np5 = el.getState();
    expect(np5.preset).toBe("narrow_passage");
    expect(np5.shortcutIterations).toBe(SMOOTHING_PRESETS.narrow_passage.shortcutIterations);
    expect(np5.result!.usedFallback).toBe(true);

    slider.value = "20";
    slider.dispatchEvent(new Event("input"));
    expect(el.getState().result!.usedFallback).toBe(false);

    // New RRT seed advances seed, Reset restores preset defaults
    const seedBefore = el.getState().rrtSeed;
    (el.shadowRoot!.getElementById("seed-btn") as HTMLButtonElement).click();
    expect(el.getState().rrtSeed).not.toBe(seedBefore);

    (el.shadowRoot!.getElementById("reset-btn") as HTMLButtonElement).click();
    expect(el.getState().rrtSeed).toBe(SMOOTHING_PRESETS.narrow_passage.rrtSeed);
    expect(el.getState().shortcutIterations).toBe(
      SMOOTHING_PRESETS.narrow_passage.shortcutIterations,
    );

    // Play/Pause toggles and disconnectedCallback stops cleanly
    const playBtn = el.shadowRoot!.getElementById("play-btn") as HTMLButtonElement;
    playBtn.click();
    expect(playBtn.textContent).toBe("Pause");
    playBtn.click();
    expect(playBtn.textContent).toBe("Play arm");

    el.remove();
  });

  it("reads initial data-preset='narrow_passage' and data-shortcut-iterations attributes", () => {
    registerPathSmoothing();
    document.body.innerHTML = `
      <path-smoothing data-preset="narrow_passage" data-shortcut-iterations="10"></path-smoothing>
    `;
    const el = document.querySelector("path-smoothing") as PathSmoothingElement;
    const state = el.getState();
    expect(state.preset).toBe("narrow_passage");
    expect(state.shortcutIterations).toBe(10);
    expect(state.result!.usedFallback).toBe(true);
    el.setAttribute("data-shortcut-iterations", "20");
    expect(el.getState().shortcutIterations).toBe(20);
    expect(el.getState().result!.usedFallback).toBe(false);
    el.remove();
  });
});
