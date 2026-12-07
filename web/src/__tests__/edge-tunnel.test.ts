// @vitest-environment jsdom
import { existsSync, readFileSync } from "node:fs";
import { resolve } from "node:path";
import { afterAll, beforeAll, describe, expect, it, vi } from "vitest";
import {
  CHAPTER04_EDGE_PRESET,
  Planar2LinkArm,
  Vec2,
  edgeCheckIndices,
  evaluateEdgeTunnelling,
} from "../core/index";
import type { EdgeTunnelElement } from "../widgets/edge-tunnel";

const noop = () => {};
const mockCtx = {
  clearRect: noop,
  fillRect: noop,
  beginPath: noop,
  moveTo: noop,
  lineTo: noop,
  arc: noop,
  stroke: noop,
  fill: noop,
  save: noop,
  restore: noop,
  setLineDash: noop,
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

describe("edgeCheck core (tunnelling & bisection)", () => {
  const arm = new Planar2LinkArm(
    CHAPTER04_EDGE_PRESET.l1,
    CHAPTER04_EDGE_PRESET.l2,
    CHAPTER04_EDGE_PRESET.obstacles,
  );
  const { qStart, qGoal } = CHAPTER04_EDGE_PRESET;

  it("tunnels at coarse edge_step=0.50 and catches the thin wall at edge_step=0.05", () => {
    const coarse = evaluateEdgeTunnelling(arm, qStart, qGoal, 0.5, "sequential");
    expect(coarse.discreteValid).toBe(true);
    expect(coarse.continuousValid).toBe(false);
    expect(coarse.tunnelled).toBe(true);
    expect(coarse.totalSamples).toBe(5);
    expect(coarse.discreteHits).toBe(0);
    expect(coarse.continuousHits).toBeGreaterThan(0);
    expect(coarse.minClearance).toBeLessThan(0);

    const fine = evaluateEdgeTunnelling(arm, qStart, qGoal, 0.05, "sequential");
    expect(fine.discreteValid).toBe(false);
    expect(fine.continuousValid).toBe(false);
    expect(fine.tunnelled).toBe(false);
    expect(fine.discreteHits).toBeGreaterThan(0);
  });

  it("checks endpoints first then midpoint in bisection order, catching asymmetric walls earlier", () => {
    expect(edgeCheckIndices(7, "bisection")).toEqual([0, 6, 3, 1, 4, 2, 5]);

    const seq = evaluateEdgeTunnelling(arm, qStart, qGoal, 0.1, "sequential");
    const bis = evaluateEdgeTunnelling(arm, qStart, qGoal, 0.1, "bisection");
    expect(seq.discreteValid).toBe(false);
    expect(bis.discreteValid).toBe(false);
    expect(bis.checksUsed).toBeLessThan(seq.checksUsed);
  });

  it("reports continuousValid=true when the thin obstacle is clear of the sweep", () => {
    const clearArm = new Planar2LinkArm(1.0, 0.8, [{ cx: -1.5, cy: -1.0, r: 0.08 }]);
    const ev = evaluateEdgeTunnelling(clearArm, qStart, qGoal, 0.5, "sequential");
    expect(ev.discreteValid).toBe(true);
    expect(ev.continuousValid).toBe(true);
    expect(ev.tunnelled).toBe(false);
    expect(ev.minClearance).toBeGreaterThan(0);
  });

  it("matches web/fixtures/edge_tunnel.json if exported by Python", () => {
    const fixturePath = [
      resolve(process.cwd(), "fixtures/edge_tunnel.json"),
      resolve(process.cwd(), "web/fixtures/edge_tunnel.json"),
    ].find((p) => existsSync(p));
    if (!fixturePath) return;
    interface EdgeFixture {
      l1: number;
      l2: number;
      cases: {
        obstacles: { cx: number; cy: number; radius: number }[];
        q_start: Vec2;
        q_goal: Vec2;
        edge_step: number;
        order: "sequential" | "bisection";
        discrete_valid: boolean;
        checks_used: number;
        total_samples: number;
      }[];
    }
    const fixture = JSON.parse(readFileSync(fixturePath, "utf-8")) as EdgeFixture;
    for (const c of fixture.cases) {
      const fArm = new Planar2LinkArm(
        fixture.l1,
        fixture.l2,
        c.obstacles.map((o) => ({ cx: o.cx, cy: o.cy, r: o.radius })),
      );
      const res = evaluateEdgeTunnelling(fArm, c.q_start, c.q_goal, c.edge_step, c.order);
      expect(res.discreteValid).toBe(c.discrete_valid);
      expect(res.checksUsed).toBe(c.checks_used);
      expect(res.totalSamples).toBe(c.total_samples);
    }
  });
});

describe("<edge-tunnel> web component", () => {
  it("registers, upgrades cleanly with fallback hidden, and updates tunnel state on controls", async () => {
    const { EdgeTunnelElement } = await import("../widgets");
    expect(customElements.get("edge-tunnel")).toBe(EdgeTunnelElement);

    document.body.innerHTML = `
      <edge-tunnel data-preset="chapter04" data-edge-step="0.50">
        <img src="figures/04_collision_capsules.png" alt="Fallback">
      </edge-tunnel>
    `;
    const el = document.querySelector("edge-tunnel") as EdgeTunnelElement;
    expect(el.shadowRoot).not.toBeNull();
    expect(el.shadowRoot!.querySelector("slot")).toBeNull();
    expect(el.getState().evaluation.tunnelled).toBe(true);

    // Click "Fine check (0.05)" button -> catches the obstacle
    const fineBtn = el.shadowRoot!.getElementById("fine-btn") as HTMLButtonElement;
    fineBtn.click();
    expect(el.getState().edgeStep).toBeCloseTo(0.05, 6);
    expect(el.getState().evaluation.tunnelled).toBe(false);
    expect(el.getState().evaluation.discreteValid).toBe(false);

    // Switch check order to bisection and verify attribute + state sync
    const orderBtn = el.shadowRoot!.getElementById("order-btn") as HTMLButtonElement;
    orderBtn.click();
    expect(el.getState().order).toBe("bisection");

    // Reset returns to coarse tunnelling default
    (el.shadowRoot!.getElementById("reset-btn") as HTMLButtonElement).click();
    expect(el.getState().edgeStep).toBeCloseTo(0.5, 6);
    expect(el.getState().evaluation.tunnelled).toBe(true);
  });
});
