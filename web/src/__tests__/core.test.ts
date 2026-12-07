import { describe, expect, it } from "vitest";
import {
  CHAPTER01_PRESET,
  Planar2LinkArm,
  PlanarStateSpace,
  Vec2,
  mulberry32,
  plan,
  prm,
  rrt,
  rrtConnect,
  rrtStar,
  segmentCircleDistance,
} from "../core/index";

function edgeIsSafe(space: PlanarStateSpace, path: Vec2[], step = 0.02): boolean {
  for (let i = 0; i < path.length - 1; i++) {
    for (const q of space.discretize(path[i], path[i + 1], step)) {
      if (!space.isValid(q)) return false;
    }
  }
  return true;
}

describe("mulberry32 PRNG", () => {
  it("produces deterministic values in [0, 1)", () => {
    const a = mulberry32(42);
    const b = mulberry32(42);
    const c = mulberry32(99);
    const seqA = Array.from({ length: 16 }, () => a());
    const seqB = Array.from({ length: 16 }, () => b());
    const seqC = Array.from({ length: 16 }, () => c());
    expect(seqA).toEqual(seqB);
    expect(seqA).not.toEqual(seqC);
    for (const v of seqA) {
      expect(v).toBeGreaterThanOrEqual(0);
      expect(v).toBeLessThan(1);
    }
  });
});

describe("Planar2LinkArm kinematics & collision", () => {
  const arm = new Planar2LinkArm(CHAPTER01_PRESET.l1, CHAPTER01_PRESET.l2, CHAPTER01_PRESET.obstacles);

  it("matches exact FK and IK round-trip across both elbow branches", () => {
    const qs: Vec2[] = [
      [0.4, 0.9],
      [-0.55, -0.95],
      [1.8, 0.45],
      [-2.1, -1.3],
    ];
    for (const q of qs) {
      const { ee } = arm.fk(q);
      const sols = arm.ik(ee[0], ee[1]);
      expect(sols.length).toBe(2);
      for (const sol of sols) {
        const ee2 = arm.fk(sol).ee;
        expect(Math.hypot(ee2[0] - ee[0], ee2[1] - ee[1])).toBeLessThan(1e-10);
      }
      const picked = arm.closestIk(ee[0], ee[1], q);
      expect(picked).not.toBeNull();
      expect(Math.hypot(picked![0] - q[0], picked![1] - q[1])).toBeLessThan(1e-10);
    }
  });

  it("returns no exact IK outside reachable annulus and clamps drag targets smoothly", () => {
    expect(arm.ik(5.0, 0.0)).toEqual([]);
    expect(arm.ik(0.05, 0.0)).toEqual([]);
    const dragged = arm.solveDragTarget(3.0, 0.0, [0.1, 0.2]);
    expect(Math.hypot(...arm.fk(dragged).ee)).toBeCloseTo(arm.l1 + arm.l2 - 1e-4, 3);
  });

  it("computes segmentCircleDistance including zero-length segment", () => {
    expect(segmentCircleDistance(0, 0, 2, 0, 1, 0.5, 0.2)).toBeCloseTo(0.3, 8);
    expect(segmentCircleDistance(0, 0, 2, 0, 1, 0.1, 0.25)).toBeCloseTo(-0.15, 8);
    expect(segmentCircleDistance(1, 1, 1, 1, 1, 1.5, 0.2)).toBeCloseTo(0.3, 8);
  });

  it("matches Chapter 01 free and colliding configurations and grid mask", () => {
    expect(arm.inCollision([-0.55, 0.95])).toBe(false);
    expect(arm.inCollision([0.85, -0.55])).toBe(true);

    const grid = arm.cspaceGrid(61);
    expect(grid.occupied.length).toBe(61 * 61);
    const mid = Math.floor(61 / 2);
    // theta1 = 0, theta2 = 0 extends horizontally to (1.8, 0), clear of both Chapter 01 disks
    expect(grid.occupied[mid * 61 + mid]).toBe(0);
    for (let r = 0; r < 61; r += 6) {
      const t2 = grid.min + (r / 60) * (grid.max - grid.min);
      for (let c = 0; c < 61; c += 6) {
        const t1 = grid.min + (c / 60) * (grid.max - grid.min);
        expect(grid.occupied[r * 61 + c] === 1).toBe(arm.inCollision([t1, t2]));
      }
    }
  });
});

describe("Sampling planners on 2-DOF C-space", () => {
  const arm = new Planar2LinkArm(CHAPTER01_PRESET.l1, CHAPTER01_PRESET.l2, CHAPTER01_PRESET.obstacles);
  const space = new PlanarStateSpace(arm);
  const qStart: Vec2 = [-0.55, 0.95];
  const qGoal: Vec2 = [-2.3, -1.0];

  it("solves collision-free paths deterministically across all four algorithms", () => {
    for (const algo of ["RRT", "RRT-Connect", "RRT*", "PRM"] as const) {
      const res1 = plan(algo, space, qStart, qGoal, { seed: 7 });
      const res2 = plan(algo, space, qStart, qGoal, { seed: 7 });
      expect(res1.path).not.toBeNull();
      expect(res1.path).toEqual(res2.path);
      expect(res1.stats.collisionChecks).toBeGreaterThan(0);
      expect(res1.events.length).toBeGreaterThan(0);
      expect(edgeIsSafe(space, res1.path!)).toBe(true);
    }
  });

  it("demonstrates goal_bias=1.0 greedy trap vs balanced exploration", () => {
    const blockedArm = new Planar2LinkArm(1.0, 0.8, [{ cx: 1.4, cy: 0.0, r: 0.28 }]);
    const blockedSpace = new PlanarStateSpace(blockedArm);
    const a: Vec2 = [0.0, -1.5];
    const b: Vec2 = [0.0, 1.5];
    expect(blockedArm.inCollision(a)).toBe(false);
    expect(blockedArm.inCollision(b)).toBe(false);

    const greedy = rrt(blockedSpace, a, b, { seed: 1, goalBias: 1.0, maxIters: 200, stepSize: 0.25 });
    const balanced = rrt(blockedSpace, a, b, { seed: 1, goalBias: 0.15, maxIters: 1500, stepSize: 0.35 });
    expect(greedy.path).toBeNull();
    expect(greedy.stats.nodes).toBeLessThan(20);
    expect(balanced.path).not.toBeNull();
    expect(edgeIsSafe(blockedSpace, balanced.path!)).toBe(true);
  });

  it("exports rrtConnect, rrtStar, prm directly and streams live onEvent stats", () => {
    expect(rrtConnect(space, qStart, qGoal, { seed: 3 }).path).not.toBeNull();
    expect(rrtStar(space, qStart, qGoal, { seed: 3, maxIters: 300 }).path).not.toBeNull();
    const checksTimeline: number[] = [];
    const prmRes = prm(space, qStart, qGoal, {
      seed: 3,
      onEvent: (_ev, st) => checksTimeline.push(st.collisionChecks),
    });
    expect(prmRes.path).not.toBeNull();
    expect(checksTimeline.length).toBe(prmRes.events.length);
    for (let i = 1; i < checksTimeline.length; i++) {
      expect(checksTimeline[i]).toBeGreaterThanOrEqual(checksTimeline[i - 1]);
    }
  });
});
