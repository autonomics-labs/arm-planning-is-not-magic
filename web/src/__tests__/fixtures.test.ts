import { readFileSync } from "node:fs";
import { resolve } from "node:path";
import { fileURLToPath } from "node:url";
import { describe, expect, it } from "vitest";
import {
  Planar2LinkArm,
  PlanarStateSpace,
  Vec2,
  mulberry32,
  plan,
  segmentCircleDistance,
} from "../core/index";

const fixturesDir = resolve(fileURLToPath(new URL(".", import.meta.url)), "../../fixtures");

function loadJson<T>(filename: string): T {
  return JSON.parse(readFileSync(resolve(fixturesDir, filename), "utf-8")) as T;
}

describe("Python-exported golden fixture parity", () => {
  it("matches web/fixtures/prng.json bit-for-bit across all seeds and uniform_2d_pi", () => {
    interface PrngFixture {
      sequences: { seed: number; uint32: number[]; float64: number[] }[];
      uniform_2d_pi: { seed: number; lower: Vec2; upper: Vec2; samples: Vec2[] };
    }
    const fixture = loadJson<PrngFixture>("prng.json");
    for (const seq of fixture.sequences) {
      const rng = mulberry32(seq.seed);
      for (let i = 0; i < seq.float64.length; i++) {
        const val = rng();
        expect(val).toBe(seq.float64[i]);
        expect(Math.round(val * 4294967296)).toBe(seq.uint32[i]);
      }
    }
    const space = new PlanarStateSpace(new Planar2LinkArm());
    const uRng = mulberry32(fixture.uniform_2d_pi.seed);
    for (const expected of fixture.uniform_2d_pi.samples) {
      const got = space.sampleUniform(uRng);
      expect(got[0]).toBe(expected[0]);
      expect(got[1]).toBe(expected[1]);
    }
  });

  it("matches web/fixtures/kinematics_2link.json FK samples and 41x41 C-space grids", () => {
    interface KinematicsFixture {
      l1: number;
      l2: number;
      fk_samples: { q: Vec2; elbow: Vec2; ee: Vec2 }[];
      cspace_grids: {
        name: string;
        l1: number;
        l2: number;
        grid_size: number;
        obstacles: { cx: number; cy: number; radius: number }[];
        link_collision: boolean[][];
      }[];
    }
    const fixture = loadJson<KinematicsFixture>("kinematics_2link.json");
    const baseArm = new Planar2LinkArm(fixture.l1, fixture.l2, []);
    for (const sample of fixture.fk_samples) {
      const pose = baseArm.fk(sample.q);
      expect(pose.elbow[0]).toBeCloseTo(sample.elbow[0], 12);
      expect(pose.elbow[1]).toBeCloseTo(sample.elbow[1], 12);
      expect(pose.ee[0]).toBeCloseTo(sample.ee[0], 12);
      expect(pose.ee[1]).toBeCloseTo(sample.ee[1], 12);
    }

    for (const g of fixture.cspace_grids) {
      const arm = new Planar2LinkArm(
        g.l1,
        g.l2,
        g.obstacles.map((o) => ({ cx: o.cx, cy: o.cy, r: o.radius })),
      );
      const grid = arm.cspaceGrid(g.grid_size);
      for (let r = 0; r < g.grid_size; r++) {
        for (let c = 0; c < g.grid_size; c++) {
          expect(grid.occupied[r * g.grid_size + c] === 1).toBe(g.link_collision[r][c]);
        }
      }
    }
  });

  it("matches web/fixtures/collision.json 2D segment-circle and arm-circle cases", () => {
    interface CollisionFixture {
      segment_circle_2d: {
        start: Vec2;
        end: Vec2;
        center: Vec2;
        radius: number;
        distance: number;
        collides: boolean;
      }[];
      arm_circle_2d: {
        l1: number;
        l2: number;
        q: Vec2;
        center: Vec2;
        radius: number;
        collides: boolean;
      }[];
    }
    const fixture = loadJson<CollisionFixture>("collision.json");
    for (const c of fixture.segment_circle_2d) {
      const surfaceDist = segmentCircleDistance(
        c.start[0],
        c.start[1],
        c.end[0],
        c.end[1],
        c.center[0],
        c.center[1],
        c.radius,
      );
      expect(surfaceDist + c.radius).toBeCloseTo(c.distance, 12);
      expect(surfaceDist <= 0).toBe(c.collides);
    }
    for (const c of fixture.arm_circle_2d) {
      const arm = new Planar2LinkArm(c.l1, c.l2, [{ cx: c.center[0], cy: c.center[1], r: c.radius }]);
      expect(arm.inCollision(c.q)).toBe(c.collides);
    }
  });

  it("matches web/fixtures/planners_2link.json traces bit-for-bit", () => {
    interface PlannerTrace {
      name: string;
      scene: string;
      algorithm: "RRT" | "RRT-Connect" | "RRT*" | "PRM";
      seed: number;
      q_start: Vec2;
      q_goal: Vec2;
      params: Record<string, number>;
      found: boolean;
      path: Vec2[] | null;
      path_length: number | null;
      stats: { iterations: number; collision_checks: number; nodes: number };
      events: Record<string, unknown>[];
    }
    interface PlannersFixture {
      l1: number;
      l2: number;
      scenes: Record<string, { obstacles: { cx: number; cy: number; radius: number }[] }>;
      traces: PlannerTrace[];
    }
    const fixture = loadJson<PlannersFixture>("planners_2link.json");
    for (const tr of fixture.traces) {
      const sceneObs = fixture.scenes[tr.scene].obstacles.map((o) => ({
        cx: o.cx,
        cy: o.cy,
        r: o.radius,
      }));
      const arm = new Planar2LinkArm(fixture.l1, fixture.l2, sceneObs);
      const space = new PlanarStateSpace(arm);
      const res = plan(tr.algorithm, space, tr.q_start, tr.q_goal, {
        seed: tr.seed,
        stepSize: tr.params.step_size,
        edgeStep: tr.params.edge_step,
        goalBias: tr.params.goal_bias,
        rewireRadius: tr.params.rewire_radius,
        refineIters: tr.params.refine_iters,
        nSamples: tr.params.n_samples,
        kNeighbors: tr.params.k_neighbors,
        maxConnectDist: tr.params.max_connect_dist,
        maxIters: tr.params.max_iters,
      });

      expect(res.path !== null, tr.name).toBe(tr.found);
      expect(res.stats.iterations, tr.name).toBe(tr.stats.iterations);
      expect(res.stats.collisionChecks, tr.name).toBe(tr.stats.collision_checks);
      expect(res.stats.nodes, tr.name).toBe(tr.stats.nodes);
      expect(res.events.length, tr.name).toBe(tr.events.length);

      if (tr.path && res.path) {
        expect(res.path.length, tr.name).toBe(tr.path.length);
        expect(res.stats.pathLength, tr.name).toBeCloseTo(tr.path_length!, 9);
        for (let i = 0; i < tr.path.length; i++) {
          expect(res.path[i][0]).toBeCloseTo(tr.path[i][0], 11);
          expect(res.path[i][1]).toBeCloseTo(tr.path[i][1], 11);
        }
      }
    }
  });
});
