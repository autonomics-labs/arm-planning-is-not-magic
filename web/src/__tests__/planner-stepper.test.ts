import { readFileSync } from "node:fs";
import { dirname, resolve } from "node:path";
import { fileURLToPath } from "node:url";
import { describe, expect, it } from "vitest";
import type { PlannerName } from "../core/planners";
import {
  liveNodeCount,
  runStepper,
  SceneName,
  STEPPER_PRESETS,
  StepperConfig,
  treeStateAt,
  pathUsesGap,
  sceneGap,
  STEPPER_SCENES,
} from "../widgets/planner-stepper";

interface Trace {
  name: string;
  scene: SceneName;
  algorithm: PlannerName;
  seed: number;
  params: { step_size?: number; goal_bias?: number; max_iters: number; rewire_radius?: number };
  found: boolean;
  path: [number, number][] | null;
  path_length: number | null;
  stats: { iterations: number; collision_checks: number; nodes: number };
  events: Record<string, unknown>[];
}

const here = dirname(fileURLToPath(import.meta.url));
const fixture = JSON.parse(readFileSync(resolve(here, "../../fixtures/planners_2link.json"), "utf8")) as {
  scenes: Record<string, { q_start: number[]; q_goal: number[] }>;
  traces: Trace[];
};

/** The widget configuration that reproduces a fixture trace (its defaults ARE the fixture parameters). */
function configFor(tr: Trace): StepperConfig {
  return {
    scene: tr.scene,
    planner: tr.algorithm,
    seed: tr.seed,
    stepSize: tr.params.step_size ?? 0.5,
    goalBias: tr.params.goal_bias ?? 0.2,
    maxIters: tr.params.max_iters,
  };
}

describe("planner stepper replays the Python planners exactly", () => {
  it("the widget's scenes are the fixture scenes", async () => {
    const { STEPPER_SCENES } = await import("../widgets/planner-stepper");
    for (const [name, scene] of Object.entries(STEPPER_SCENES)) {
      expect(scene.qStart).toEqual(fixture.scenes[name].q_start);
      expect(scene.qGoal).toEqual(fixture.scenes[name].q_goal);
    }
  });

  for (const tr of fixture.traces) {
    it(`${tr.name}: same stats, path and events as Python`, () => {
      if (tr.params.rewire_radius !== undefined) {
        expect(tr.params.rewire_radius).toBeCloseTo(1.6 * (tr.params.step_size ?? 0.5), 12);
      }
      const run = runStepper(configFor(tr));
      expect(run.result.stats.iterations).toBe(tr.stats.iterations);
      expect(run.result.stats.collisionChecks).toBe(tr.stats.collision_checks);
      expect(run.result.stats.nodes).toBe(tr.stats.nodes);
      expect(run.result.path !== null).toBe(tr.found);
      if (tr.path && run.result.path) {
        expect(run.result.path.length).toBe(tr.path.length);
        run.result.path.forEach((q, i) => {
          expect(q[0]).toBe(tr.path![i][0]);
          expect(q[1]).toBe(tr.path![i][1]);
        });
      }
      // Every recorded frame is one Python event, in the same order.
      expect(run.frames.map((f) => f.event.kind)).toEqual(tr.events.map((e) => e.kind));
    });

    it(`${tr.name}: live counters climb to the final numbers without jumps`, () => {
      const run = runStepper(configFor(tr));
      let previous = 0;
      for (const frame of run.frames) {
        expect(frame.stats.collisionChecks).toBeGreaterThanOrEqual(previous);
        previous = frame.stats.collisionChecks;
      }
      const atEnd = treeStateAt(run, run.frames.length);
      expect(atEnd.collisionChecks).toBe(tr.stats.collision_checks);
      expect(atEnd.iterations).toBe(tr.stats.iterations);
      expect(liveNodeCount(run, atEnd)).toBe(tr.stats.nodes);
    });
  }

  it("RRT* rewires show up: the child hangs off its new parent afterwards", () => {
    const run = runStepper({ ...STEPPER_PRESETS.chapter05, planner: "RRT*" });
    const i = run.frames.findIndex((f) => f.event.kind === "rewire");
    expect(i).toBeGreaterThan(0);
    const ev = run.frames[i].event;
    if (ev.kind !== "rewire") throw new Error("unreachable");
    const tree = treeStateAt(run, i + 1);
    const edge = tree.edges.get(`start:${ev.qChild[0]},${ev.qChild[1]}`);
    expect(edge?.from).toEqual(ev.qNewParent);
    expect(tree.rewireCount).toBeGreaterThan(0);
  });
});

describe("Break-it presets behave the way their prompts set up", () => {
  const stats = (name: string) => runStepper(STEPPER_PRESETS[name]).result;

  it("goal bias 1.0: RRT rams the obstacle and never leaves the start", () => {
    const r = stats("greedy");
    expect(r.path).toBeNull();
    expect(r.stats.nodes).toBe(2);
  });

  it("step size 3.0: a path in fewer iterations, but a longer one", () => {
    const big = stats("big_steps");
    const base = stats("chapter05");
    expect(big.path).not.toBeNull();
    expect(big.stats.iterations).toBeLessThan(base.stats.iterations);
    expect(big.stats.pathLength).toBeGreaterThan(base.stats.pathLength);
  });

  it("narrow passage: solvable; over 30 seeds RRT's median check count is not higher than with one disk", () => {
    const median = (scene: SceneName) => {
      const checks = Array.from({ length: 30 }, (_, k) =>
        runStepper({ ...STEPPER_PRESETS.chapter05, scene, seed: k + 1 }).result.stats.collisionChecks,
      ).sort((a, b) => a - b);
      return checks[15];
    };
    expect(stats("narrow_passage").path).not.toBeNull();
    expect(median("narrow_passage")).toBeLessThanOrEqual(median("single_disk"));
  });

  it("narrow passage: RRT goes around the gap on every one of 30 seeds, which the outcome line reports", () => {
    const scene = STEPPER_SCENES.narrow_passage;
    for (let seed = 1; seed <= 30; seed++) {
      const { path } = runStepper({ ...STEPPER_PRESETS.narrow_passage, seed }).result;
      expect(path, `seed ${seed} finds a path`).not.toBeNull();
      expect(pathUsesGap(path!, scene), `seed ${seed} goes around`).toBe(false);
    }
  });

  it("pathUsesGap: a pose that reaches between the disks counts, one beside them doesn't, one-disk scenes have no gap", () => {
    const scene = STEPPER_SCENES.narrow_passage;
    expect(sceneGap(scene)).toEqual([
      [1.25, 0.07],
      [1.25, -0.17],
    ].map(([x, y]) => [expect.closeTo(x, 12), expect.closeTo(y, 12)]));
    expect(pathUsesGap([[-0.04, 0], [-0.04, 0]], scene)).toBe(true); // forearm crosses x = 1.25 at y ≈ -0.05
    expect(pathUsesGap([[1.2, 0], [1.2, 0]], scene)).toBe(false);
    expect(sceneGap(STEPPER_SCENES.single_disk)).toBeNull();
    expect(pathUsesGap([[-0.04, 0]], STEPPER_SCENES.single_disk)).toBe(false);
  });
});
