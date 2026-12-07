/**
 * <planner-stepper>: watch a sampling-based planner think, one event at a time (Widget 2, Chapter 05).
 *
 * How it works: `runStepper()` runs the seeded planner from `core/planners.ts` once and records every
 * event it emits (sample, extend, rewire, connect) together with the live statistics at that moment
 * (`onEvent`). The element then *replays* those frames. So what you watch is exactly the trace the
 * golden fixtures check against Python's `planners/scratch.py`, bit for bit.
 *
 * Configuration (data-* only): data-preset ("chapter05" | "narrow_passage" | "greedy" | "big_steps"),
 * data-planner ("RRT" | "RRT-Connect" | "RRT*" | "PRM"), data-scene ("single_disk" | "narrow_passage"),
 * data-seed, data-step, data-goal-bias.
 */

import { CircleObstacle, CSpaceGrid, Planar2LinkArm, Vec2 } from "../core/planar2link";
import {
  PlanarStateSpace,
  plan,
  PlannerEvent,
  PlannerName,
  PlannerStats,
  PlanResult,
} from "../core/planners";
import { followPageScheme, prefersReducedMotion } from "./page-theme";

// ---------------------------------------------------------------------------
// Pure part: scenes, presets, and the recorded run (no DOM; unit-tested)
// ---------------------------------------------------------------------------

export type SceneName = "single_disk" | "narrow_passage";

export interface StepperScene {
  label: string;
  obstacles: CircleObstacle[];
  qStart: Vec2;
  qGoal: Vec2;
}

/** The same 2-link scenes as tools/export_fixtures.py (arm lengths 1.0 m and 0.8 m). */
export const STEPPER_SCENES: Record<SceneName, StepperScene> = {
  single_disk: {
    label: "One disk",
    obstacles: [{ cx: 1.2, cy: 0.5, r: 0.3 }],
    qStart: [-0.4, 0.6],
    qGoal: [1.2, -0.5],
  },
  narrow_passage: {
    label: "Narrow passage",
    obstacles: [
      { cx: 1.25, cy: 0.35, r: 0.28 },
      { cx: 1.25, cy: -0.45, r: 0.28 },
    ],
    qStart: [-0.8, 0.5],
    qGoal: [1.0, -0.6],
  },
};

/** The workspace gap of a two-disk scene: the segment joining the disks' facing edges. Null for other scenes. */
export function sceneGap(scene: StepperScene): [Vec2, Vec2] | null {
  if (scene.obstacles.length !== 2) return null;
  const [a, b] = scene.obstacles;
  const d = Math.hypot(b.cx - a.cx, b.cy - a.cy);
  const ux = (b.cx - a.cx) / d;
  const uy = (b.cy - a.cy) / d;
  return [
    [a.cx + ux * a.r, a.cy + uy * a.r],
    [b.cx - ux * b.r, b.cy - uy * b.r],
  ];
}

function segmentsCross(p: Vec2, q: Vec2, r: Vec2, s: Vec2): boolean {
  const side = (o: Vec2, a: Vec2, b: Vec2) => (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
  return side(r, s, p) * side(r, s, q) < 0 && side(p, q, r) * side(p, q, s) < 0;
}

/** Does the arm reach through the scene's gap anywhere along the path (sampled every 0.02 rad)? */
export function pathUsesGap(path: Vec2[], scene: StepperScene, l1 = 1.0, l2 = 0.8): boolean {
  const gap = sceneGap(scene);
  if (!gap) return false;
  for (let i = 0; i + 1 < path.length; i++) {
    const [a, b] = [path[i], path[i + 1]];
    const n = Math.max(1, Math.ceil(Math.hypot(b[0] - a[0], b[1] - a[1]) / 0.02));
    for (let k = 0; k <= n; k++) {
      const t1 = a[0] + (b[0] - a[0]) * (k / n);
      const t2 = a[1] + (b[1] - a[1]) * (k / n);
      const elbow: Vec2 = [l1 * Math.cos(t1), l1 * Math.sin(t1)];
      const tip: Vec2 = [elbow[0] + l2 * Math.cos(t1 + t2), elbow[1] + l2 * Math.sin(t1 + t2)];
      if (segmentsCross([0, 0], elbow, gap[0], gap[1]) || segmentsCross(elbow, tip, gap[0], gap[1])) return true;
    }
  }
  return false;
}

export const PLANNER_NAMES: PlannerName[] = ["RRT", "RRT-Connect", "RRT*", "PRM"];

export interface StepperConfig {
  scene: SceneName;
  planner: PlannerName;
  seed: number;
  stepSize: number;
  goalBias: number;
  maxIters: number;
}

export interface StepperPreset extends StepperConfig {
  /** Button label. */
  label: string;
  /** "Predict, then try" question shown when the preset is chosen. */
  prompt: string;
}

/** Defaults match the Python fixture traces, so the numbers you see equal Python's. */
export const STEPPER_PRESETS: Record<string, StepperPreset> = {
  chapter05: {
    label: "Chapter default",
    scene: "single_disk",
    planner: "RRT",
    seed: 1,
    stepSize: 0.5,
    goalBias: 0.2,
    maxIters: 400,
    prompt:
      "Press Play. RRT samples a random configuration, finds the nearest tree node and steps toward it. " +
      "Predict: will the tree grow evenly, or rush into the big empty regions first?",
  },
  narrow_passage: {
    label: "Narrow passage",
    scene: "narrow_passage",
    planner: "RRT",
    seed: 1,
    stepSize: 0.5,
    goalBias: 0.2,
    maxIters: 400,
    prompt:
      "Two disks sit close together, with a thin gap between them. Predict: will RRT's path squeeze through " +
      "the gap, and will it need more collision checks than with one disk? Run a few seeds and read the outcome line.",
  },
  greedy: {
    label: "Goal bias 1.0",
    scene: "single_disk",
    planner: "RRT",
    seed: 1,
    stepSize: 0.5,
    goalBias: 1.0,
    maxIters: 60,
    prompt:
      "Every sample is now the goal itself. Predict: does aiming straight at the goal make RRT faster, or " +
      "does it get stuck against the obstacle?",
  },
  big_steps: {
    label: "Step size 3.0",
    scene: "single_disk",
    planner: "RRT",
    seed: 1,
    stepSize: 3.0,
    goalBias: 0.2,
    maxIters: 400,
    prompt:
      "Each extension may now reach 3 rad, almost half of C-space. Predict: will RRT find a path faster or " +
      "slower than with 0.5 rad steps, and will that path be shorter or longer?",
  },
};

export interface StepFrame {
  event: PlannerEvent;
  /** Statistics right after this event (collision checks so far, iterations so far). */
  stats: PlannerStats;
}

export interface StepperRun {
  config: StepperConfig;
  result: PlanResult;
  frames: StepFrame[];
}

/** Run the planner once and record every event with the live statistics at that moment. */
export function runStepper(config: StepperConfig): StepperRun {
  const scene = STEPPER_SCENES[config.scene];
  const space = new PlanarStateSpace(new Planar2LinkArm(1.0, 0.8, scene.obstacles));
  const frames: StepFrame[] = [];
  const result = plan(config.planner, space, scene.qStart, scene.qGoal, {
    seed: config.seed,
    stepSize: config.stepSize,
    goalBias: config.goalBias,
    maxIters: config.maxIters,
    edgeStep: 0.1,
    rewireRadius: 1.6 * config.stepSize, // 0.8 at the default step, as in the fixtures
    refineIters: 40,
    nSamples: 60,
    kNeighbors: 10,
    maxConnectDist: 2.0,
    onEvent: (event, stats) => frames.push({ event, stats: { ...stats } }),
  });
  return { config: { ...config }, result, frames };
}

/** What the picture shows after the first `count` frames: the tree, the latest sample, recent rewires. */
export interface TreeState {
  edges: Map<string, { from: Vec2; to: Vec2; tree: "start" | "goal" | "roadmap" }>;
  roadmapNodes: Vec2[];
  lastSample: Vec2 | null;
  rewires: { child: Vec2; oldParent: Vec2; newParent: Vec2; at: number }[];
  connects: { from: Vec2; to: Vec2 }[];
  iterations: number;
  collisionChecks: number;
  rewireCount: number;
}

// Edges are keyed by (tree, child): when RRT-Connect's two trees meet, both hold a node at the same point.
const key = (tree: string, q: Vec2): string => `${tree}:${q[0]},${q[1]}`;

export function treeStateAt(run: StepperRun, count: number): TreeState {
  const state: TreeState = {
    edges: new Map(),
    roadmapNodes: [],
    lastSample: null,
    rewires: [],
    connects: [],
    iterations: 0,
    collisionChecks: 0,
    rewireCount: 0,
  };
  const n = Math.min(count, run.frames.length);
  for (let i = 0; i < n; i++) {
    const { event, stats } = run.frames[i];
    state.iterations = stats.iterations;
    state.collisionChecks = stats.collisionChecks;
    if (event.kind === "sample") {
      state.lastSample = event.q;
    } else if (event.kind === "extend") {
      if (event.tree === "roadmap") state.roadmapNodes.push(event.qTo);
      else state.edges.set(key(event.tree, event.qTo), { from: event.qFrom, to: event.qTo, tree: event.tree });
    } else if (event.kind === "rewire") {
      // RRT*: the child keeps its place but hangs off a cheaper parent now.
      // RRT* has a single tree, the start tree.
      state.edges.set(key("start", event.qChild), { from: event.qNewParent, to: event.qChild, tree: "start" });
      state.rewires.push({ child: event.qChild, oldParent: event.qOldParent, newParent: event.qNewParent, at: i });
      state.rewireCount += 1;
    } else {
      state.connects.push({ from: event.qFrom, to: event.qTo });
    }
  }
  if (n === run.frames.length) {
    // Checks made after the last event (e.g. a final failed edge) count too.
    state.iterations = run.result.stats.iterations;
    state.collisionChecks = run.result.stats.collisionChecks;
  }
  return state;
}

/** Nodes in the tree(s) so far: the root(s), every extension, and the goal once it is connected. */
export function liveNodeCount(run: StepperRun, tree: TreeState): number {
  const planner = run.config.planner;
  if (planner === "PRM") return 2 + tree.roadmapNodes.length; // start + goal + roadmap samples
  if (planner === "RRT-Connect") return 2 + tree.edges.size; // one root per tree; connecting adds no node
  return 1 + tree.edges.size + tree.connects.length; // RRT / RRT*: the goal joins the tree when connected
}

// ---------------------------------------------------------------------------
// The custom element
// ---------------------------------------------------------------------------

const STYLES = `
  :host {
    display: block;
    font-family: system-ui, -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;
    color: var(--ps-fg, #1e293b);
    --ps-bg: #ffffff;
    --ps-surface: #f8fafc;
    --ps-border: #cbd5e1;
    --ps-muted: #475569;
    --ps-obstacle: rgba(213, 94, 0, 0.30);
    --ps-start-tree: #0072b2;
    --ps-goal-tree: #e69f00;
    --ps-rewire-new: #009e73;
    --ps-rewire-old: #d55e00;
    --ps-path: #000000;
    --ps-accent: #0072b2;
    margin: 1.25rem 0;
  }
  :host([data-dark]) { /* set by followPageScheme(): works in every browser, unlike host-context */
    --ps-fg: #e2e8f0;
    --ps-bg: #1e2129;
    --ps-surface: #262a35;
    --ps-border: #3f4756;
    --ps-muted: #94a3b8;
    --ps-obstacle: rgba(251, 146, 60, 0.32);
    --ps-start-tree: #38bdf8;
    --ps-goal-tree: #fbbf24;
    --ps-rewire-new: #34d399;
    --ps-rewire-old: #fb923c;
    --ps-path: #ffffff;
    --ps-accent: #38bdf8;
  }
  .card { background: var(--ps-bg); border: 1px solid var(--ps-border); border-radius: 10px;
          padding: 14px 16px; box-shadow: 0 2px 8px rgba(15, 23, 42, 0.06); }
  .header { display: flex; flex-wrap: wrap; justify-content: space-between; align-items: center;
            gap: 8px; margin-bottom: 10px; }
  .title { font-weight: 700; font-size: 0.98rem; }
  .layout { display: grid; grid-template-columns: minmax(260px, 1.15fr) minmax(220px, 1fr); gap: 14px; }
  @media (max-width: 640px) { .layout { grid-template-columns: 1fr; } }
  canvas { width: 100%; aspect-ratio: 1 / 1; display: block; border-radius: 6px; background: var(--ps-surface);
           border: 1px solid var(--ps-border); }
  .side { display: flex; flex-direction: column; gap: 10px; font-size: 0.82rem; }
  label.row { display: flex; flex-direction: column; gap: 3px; }
  .row-top { display: flex; justify-content: space-between; font-variant-numeric: tabular-nums; }
  select, input[type="number"] { font: inherit; padding: 4px 6px; border-radius: 6px;
           border: 1px solid var(--ps-border); background: var(--ps-surface); color: var(--ps-fg); }
  input[type="range"] { width: 100%; accent-color: var(--ps-accent); cursor: pointer; }
  .buttons { display: flex; flex-wrap: wrap; gap: 6px; }
  button { font: inherit; font-size: 0.8rem; font-weight: 600; padding: 6px 10px; border-radius: 6px;
           border: 1px solid var(--ps-border); background: var(--ps-surface); color: var(--ps-fg); cursor: pointer; }
  button:hover { border-color: var(--ps-accent); }
  button:focus-visible, input:focus-visible, select:focus-visible { outline: 2px solid var(--ps-accent); outline-offset: 2px; }
  .counters { display: grid; grid-template-columns: 1fr 1fr; gap: 6px; }
  .counter { background: var(--ps-surface); border: 1px solid var(--ps-border); border-radius: 6px; padding: 6px 8px; }
  .counter .label { color: var(--ps-muted); font-size: 0.72rem; }
  .counter .value { font-weight: 700; font-size: 1.05rem; font-variant-numeric: tabular-nums; }
  .legend { display: flex; flex-wrap: wrap; gap: 4px 12px; color: var(--ps-muted); font-size: 0.74rem; margin-top: 6px; }
  .swatch { display: inline-block; width: 14px; height: 3px; vertical-align: middle; margin-right: 4px; }
  .breakit { margin-top: 12px; display: flex; flex-wrap: wrap; align-items: center; gap: 6px; font-size: 0.82rem; }
  .prompt { margin-top: 10px; padding: 8px 10px; border-left: 3px solid var(--ps-accent); background: var(--ps-surface);
            border-radius: 0 6px 6px 0; font-size: 0.82rem; line-height: 1.45; }
  .outcome { margin-top: 6px; font-size: 0.82rem; color: var(--ps-muted); min-height: 1.2em; }
`;

const BaseElement: typeof HTMLElement =
  typeof HTMLElement !== "undefined" ? HTMLElement : (class {} as typeof HTMLElement);

const PLANNER_ATTR_NAMES = new Set<string>(PLANNER_NAMES);

export class PlannerStepperElement extends BaseElement {
  static observedAttributes = ["data-preset", "data-planner", "data-scene", "data-seed", "data-step", "data-goal-bias"];

  private root: ShadowRoot;
  private config: StepperConfig = { ...STEPPER_PRESETS.chapter05 };
  private prompt = STEPPER_PRESETS.chapter05.prompt;
  private run: StepperRun | null = null;
  private shown = 0; // frames applied so far
  private playing = false;
  // Events per second. People who ask for less motion get a slow default (they can still speed it up).
  private speed = prefersReducedMotion() ? 5 : 30;
  private rafId: number | null = null;
  private lastTick = 0;
  private gridCache = new Map<SceneName, CSpaceGrid>();
  private bitmapCache = new Map<string, HTMLCanvasElement>();
  private els: Record<string, HTMLElement> = {};

  constructor() {
    super();
    this.root = this.attachShadow({ mode: "open" });
    this.buildDom();
  }

  private stopFollowingScheme: (() => void) | null = null;

  connectedCallback(): void {
    this.applyAttributes();
    this.restart();
    this.stopFollowingScheme = followPageScheme(this, () => this.render()); // canvas colours come from CSS
  }

  disconnectedCallback(): void {
    this.stopPlaying();
    this.stopFollowingScheme?.();
    this.stopFollowingScheme = null;
  }

  attributeChangedCallback(): void {
    if (!this.isConnected) return;
    this.applyAttributes();
    this.restart();
  }

  /** Current run and position, for tests and debugging. */
  getState(): { config: StepperConfig; shown: number; total: number; tree: TreeState | null } {
    return {
      config: { ...this.config },
      shown: this.shown,
      total: this.run?.frames.length ?? 0,
      tree: this.run ? treeStateAt(this.run, this.shown) : null,
    };
  }

  private applyAttributes(): void {
    const preset = STEPPER_PRESETS[this.getAttribute("data-preset") ?? ""];
    if (preset) {
      this.config = { ...preset };
      this.prompt = preset.prompt;
    }
    const plannerAttr = this.getAttribute("data-planner");
    if (plannerAttr && PLANNER_ATTR_NAMES.has(plannerAttr)) this.config.planner = plannerAttr as PlannerName;
    const sceneAttr = this.getAttribute("data-scene");
    if (sceneAttr && sceneAttr in STEPPER_SCENES) this.config.scene = sceneAttr as SceneName;
    const num = (name: string, lo: number, hi: number): number | null => {
      const v = Number(this.getAttribute(name));
      return this.hasAttribute(name) && Number.isFinite(v) ? Math.min(hi, Math.max(lo, v)) : null;
    };
    this.config.seed = Math.round(num("data-seed", 1, 99999) ?? this.config.seed);
    this.config.stepSize = num("data-step", 0.1, 3.0) ?? this.config.stepSize;
    this.config.goalBias = num("data-goal-bias", 0, 1) ?? this.config.goalBias;
  }

  // -- DOM ------------------------------------------------------------------

  private buildDom(): void {
    const plannerOptions = PLANNER_NAMES.map((p) => `<option value="${p}">${p}</option>`).join("");
    const sceneOptions = (Object.keys(STEPPER_SCENES) as SceneName[])
      .map((s) => `<option value="${s}">${STEPPER_SCENES[s].label}</option>`)
      .join("");
    const presetButtons = Object.entries(STEPPER_PRESETS)
      .filter(([name]) => name !== "chapter05")
      .map(([name, p]) => `<button type="button" data-preset-btn="${name}">${p.label}</button>`)
      .join("");
    this.root.innerHTML = `
      <style>${STYLES}</style>
      <div class="card" role="region" aria-label="Sampling-based planner stepper">
        <div class="header">
          <span class="title">Planner stepper: watch the search, one event at a time</span>
        </div>
        <div class="layout">
          <div>
            <canvas id="canvas" width="520" height="520" role="img" tabindex="0"
              aria-label="Configuration space of a 2-link arm: forbidden regions, start and goal, and the planner's tree. Keyboard: Right arrow steps, Space plays or pauses."></canvas>
            <div class="legend">
              <span><span class="swatch" style="background: var(--ps-start-tree)"></span>start tree</span>
              <span><span class="swatch" style="background: var(--ps-goal-tree)"></span>goal tree</span>
              <span><span class="swatch" style="background: var(--ps-rewire-new)"></span>RRT* rewire (new parent)</span>
              <span><span class="swatch" style="background: var(--ps-path); height: 4px"></span>path</span>
            </div>
          </div>
          <div class="side">
            <label class="row">Planner <select id="planner">${plannerOptions}</select></label>
            <label class="row">Scene <select id="scene">${sceneOptions}</select></label>
            <label class="row"><span class="row-top"><span>Step size [rad]</span><strong id="step-val"></strong></span>
              <input id="step" type="range" min="0.1" max="3" step="0.1" aria-label="Step size in radians"></label>
            <label class="row"><span class="row-top"><span>Goal bias</span><strong id="bias-val"></strong></span>
              <input id="bias" type="range" min="0" max="1" step="0.05" aria-label="Goal bias: fraction of samples that are the goal"></label>
            <label class="row"><span class="row-top"><span>Seed</span></span>
              <span class="buttons"><input id="seed" type="number" min="1" max="99999" step="1" aria-label="Random seed" style="width: 6em">
              <button type="button" id="reseed" title="Pick a new random seed">New seed</button></span></label>
            <div class="buttons">
              <button type="button" id="step-btn" title="Apply one planner event (right arrow)">Step</button>
              <button type="button" id="play-btn" title="Play or pause (Space on the picture)">Play</button>
              <button type="button" id="end-btn">To the end</button>
              <button type="button" id="reset-btn">Reset</button>
            </div>
            <label class="row"><span class="row-top"><span>Speed</span><strong id="speed-val"></strong></span>
              <input id="speed" type="range" min="1" max="200" step="1" aria-label="Playback speed in events per second"></label>
            <div class="counters" id="counters" role="status" aria-live="polite">
              <div class="counter"><div class="label">Iteration</div><div class="value" id="c-iter">0</div></div>
              <div class="counter"><div class="label">Collision checks</div><div class="value" id="c-checks">0</div></div>
              <div class="counter"><div class="label">Tree nodes</div><div class="value" id="c-nodes">0</div></div>
              <div class="counter"><div class="label">Path length</div><div class="value" id="c-path">–</div></div>
            </div>
          </div>
        </div>
        <div class="breakit"><strong>Break it:</strong>${presetButtons}
          <button type="button" data-preset-btn="chapter05">Back to default</button></div>
        <div class="prompt" id="prompt"></div>
        <div class="outcome" id="outcome" aria-live="polite"></div>
      </div>
    `;
    for (const id of ["canvas", "planner", "scene", "step", "step-val", "bias", "bias-val", "seed", "reseed",
      "step-btn", "play-btn", "end-btn", "reset-btn", "speed", "speed-val", "c-iter", "c-checks", "c-nodes",
      "c-path", "prompt", "outcome", "counters"]) {
      this.els[id] = this.root.getElementById(id) as HTMLElement;
    }
    this.bindEvents();
  }

  private bindEvents(): void {
    const input = (id: string) => this.els[id] as HTMLInputElement;
    const onConfig = () => {
      this.config = {
        ...this.config,
        planner: (this.els.planner as HTMLSelectElement).value as PlannerName,
        scene: (this.els.scene as HTMLSelectElement).value as SceneName,
        stepSize: Number(input("step").value),
        goalBias: Number(input("bias").value),
        seed: Math.max(1, Math.round(Number(input("seed").value) || 1)),
      };
      this.restart();
    };
    for (const id of ["planner", "scene", "step", "bias", "seed"]) this.els[id].addEventListener("change", onConfig);
    input("step").addEventListener("input", () => (this.els["step-val"].textContent = Number(input("step").value).toFixed(1)));
    input("bias").addEventListener("input", () => (this.els["bias-val"].textContent = Number(input("bias").value).toFixed(2)));
    this.els.reseed.addEventListener("click", () => {
      input("seed").value = String(1 + Math.floor(Math.random() * 9999));
      onConfig();
    });
    input("speed").addEventListener("input", () => {
      this.speed = Number(input("speed").value);
      this.els["speed-val"].textContent = `${this.speed} events/s`;
    });
    this.els["step-btn"].addEventListener("click", () => this.advance(1));
    this.els["play-btn"].addEventListener("click", () => (this.playing ? this.stopPlaying() : this.startPlaying()));
    this.els["end-btn"].addEventListener("click", () => this.advance(Number.POSITIVE_INFINITY));
    this.els["reset-btn"].addEventListener("click", () => this.restart());
    this.root.querySelectorAll<HTMLButtonElement>("[data-preset-btn]").forEach((btn) =>
      btn.addEventListener("click", () => {
        const preset = STEPPER_PRESETS[btn.dataset.presetBtn ?? ""];
        if (!preset) return;
        this.config = { ...preset };
        this.prompt = preset.prompt;
        this.restart();
      }),
    );
    this.root.querySelector(".card")?.addEventListener("keydown", (e) => {
      const ev = e as KeyboardEvent;
      const target = ev.target as HTMLElement;
      // Keys typed into a control (and Space/Enter on a button) belong to that control, not to the shortcuts.
      if (["INPUT", "SELECT", "BUTTON", "TEXTAREA"].includes(target.tagName)) return;
      if (ev.key === "ArrowRight") { this.advance(1); ev.preventDefault(); }
      if (ev.key === " ") { (this.playing ? this.stopPlaying() : this.startPlaying()); ev.preventDefault(); }
    });
  }

  // -- Playback ---------------------------------------------------------------

  /** New configuration (or Reset): plan once, rewind to the first frame. */
  private restart(): void {
    this.stopPlaying();
    this.run = runStepper(this.config);
    this.shown = 0;
    this.syncControls();
    this.render();
  }

  private advance(n: number): void {
    if (!this.run) return;
    this.shown = Math.min(this.run.frames.length, this.shown + n);
    if (this.shown >= this.run.frames.length) this.stopPlaying();
    this.render();
  }

  private startPlaying(): void {
    if (!this.run || typeof requestAnimationFrame === "undefined") return;
    if (this.shown >= this.run.frames.length) this.shown = 0;
    this.playing = true;
    this.els["play-btn"].textContent = "Pause";
    this.setLive(false);
    this.lastTick = 0;
    let carry = 0;
    const tick = (t: number) => {
      if (!this.playing) return;
      if (this.lastTick) carry += ((t - this.lastTick) / 1000) * this.speed;
      this.lastTick = t;
      const whole = Math.floor(carry);
      if (whole > 0) {
        carry -= whole;
        this.advance(whole);
      }
      if (this.playing) this.rafId = requestAnimationFrame(tick);
    };
    this.rafId = requestAnimationFrame(tick);
  }

  private stopPlaying(): void {
    this.playing = false;
    if (this.rafId !== null && typeof cancelAnimationFrame !== "undefined") cancelAnimationFrame(this.rafId);
    this.rafId = null;
    const btn = this.els["play-btn"];
    if (btn) btn.textContent = "Play";
    this.setLive(true);
  }

  /** Screen readers hear the counters and outcome when playback pauses or ends, not 200 times a second. */
  private setLive(on: boolean): void {
    for (const id of ["counters", "outcome"]) this.els[id]?.setAttribute("aria-live", on ? "polite" : "off");
  }

  private syncControls(): void {
    const input = (id: string) => this.els[id] as HTMLInputElement;
    (this.els.planner as HTMLSelectElement).value = this.config.planner;
    (this.els.scene as HTMLSelectElement).value = this.config.scene;
    input("step").value = String(this.config.stepSize);
    input("bias").value = String(this.config.goalBias);
    input("seed").value = String(this.config.seed);
    input("speed").value = String(this.speed);
    this.els["step-val"].textContent = this.config.stepSize.toFixed(1);
    this.els["bias-val"].textContent = this.config.goalBias.toFixed(2);
    this.els["speed-val"].textContent = `${this.speed} events/s`;
    // Goal bias only exists in single-tree planners.
    (input("bias") as HTMLInputElement).disabled = this.config.planner === "RRT-Connect" || this.config.planner === "PRM";
    this.els.prompt.innerHTML = `<strong>Predict, then try:</strong> ${this.prompt}`;
  }

  // -- Drawing ------------------------------------------------------------------

  private render(): void {
    if (!this.run) return;
    const tree = treeStateAt(this.run, this.shown);
    const done = this.shown >= this.run.frames.length;
    const { result } = this.run;

    const nodes = liveNodeCount(this.run, tree);
    this.els["c-iter"].textContent = String(tree.iterations);
    this.els["c-checks"].textContent = String(tree.collisionChecks);
    this.els["c-nodes"].textContent = String(nodes);
    this.els["c-path"].textContent = done && result.path ? `${result.stats.pathLength.toFixed(2)} rad` : "–";
    const scene = STEPPER_SCENES[this.config.scene];
    const gapNote = !result.path || !sceneGap(scene)
      ? ""
      : pathUsesGap(result.path, scene)
        ? " Through the gap: yes."
        : " Through the gap: no, the path goes around both disks. A narrow passage only slows RRT down when it is " +
          "the only way through.";
    this.els.outcome.textContent = !done
      ? `Event ${this.shown} of ${this.run.frames.length}`
      : result.path
        ? `Found a path after ${result.stats.iterations} iterations and ${result.stats.collisionChecks} collision checks` +
          (tree.rewireCount ? `, with ${tree.rewireCount} rewires along the way.` : ".") + gapNote
        : `No path within ${this.config.maxIters} iterations (${result.stats.collisionChecks} collision checks spent).`;

    this.draw(tree, done ? result.path : null);
  }

  private draw(tree: TreeState, path: Vec2[] | null): void {
    const canvas = this.els.canvas as HTMLCanvasElement;
    const ctx = canvas.getContext?.("2d");
    if (!ctx) return; // jsdom without canvas
    const css = getComputedStyle(this);
    const color = (name: string, fallback: string) => css.getPropertyValue(name).trim() || fallback;
    const W = canvas.width;
    const toPx = (q: Vec2): [number, number] => [
      ((q[0] + Math.PI) / (2 * Math.PI)) * W,
      W - ((q[1] + Math.PI) / (2 * Math.PI)) * W,
    ];
    const line = (a: Vec2, b: Vec2, stroke: string, width: number, dash: number[] = []) => {
      const [x1, y1] = toPx(a);
      const [x2, y2] = toPx(b);
      ctx.strokeStyle = stroke;
      ctx.lineWidth = width;
      ctx.setLineDash(dash);
      ctx.beginPath();
      ctx.moveTo(x1, y1);
      ctx.lineTo(x2, y2);
      ctx.stroke();
      ctx.setLineDash([]);
    };
    const dot = (q: Vec2, r: number, fill: string, stroke?: string) => {
      const [x, y] = toPx(q);
      ctx.beginPath();
      ctx.arc(x, y, r, 0, 2 * Math.PI);
      ctx.fillStyle = fill;
      ctx.fill();
      if (stroke) {
        ctx.strokeStyle = stroke;
        ctx.lineWidth = 2;
        ctx.stroke();
      }
    };

    ctx.clearRect(0, 0, W, W);
    ctx.drawImage(this.obstacleBitmap(color("--ps-obstacle", "rgba(213,94,0,0.3)")), 0, 0, W, W);

    const startColor = color("--ps-start-tree", "#0072b2");
    const goalColor = color("--ps-goal-tree", "#e69f00");
    for (const edge of tree.edges.values()) line(edge.from, edge.to, edge.tree === "goal" ? goalColor : startColor, 1.4);
    for (const q of tree.roadmapNodes) dot(q, 2.6, startColor);
    for (const c of tree.connects) line(c.from, c.to, color("--ps-rewire-new", "#009e73"), 2.2);

    // Rewires from the last few events stay highlighted: the edge that was dropped and the new one.
    for (const rw of tree.rewires.filter((r) => this.shown - r.at <= 12)) {
      line(rw.oldParent, rw.child, color("--ps-rewire-old", "#d55e00"), 1.6, [4, 3]);
      line(rw.newParent, rw.child, color("--ps-rewire-new", "#009e73"), 3);
    }
    if (path) for (let i = 0; i + 1 < path.length; i++) line(path[i], path[i + 1], color("--ps-path", "#000"), 3.5);
    if (tree.lastSample && !path) dot(tree.lastSample, 4.5, "transparent", color("--ps-fg", "#1e293b"));

    const scene = STEPPER_SCENES[this.config.scene];
    dot(scene.qStart, 7, "#009e73", "#ffffff");
    dot(scene.qGoal, 7, "#f0e442", "#000000");
    ctx.fillStyle = color("--ps-muted", "#475569");
    ctx.font = "12px system-ui, sans-serif";
    ctx.fillText("θ₁ →", W - 34, W - 6);
    ctx.fillText("↑ θ₂", 4, 14);
  }

  /** C-obstacle picture for the current scene, rendered once and reused. */
  private obstacleBitmap(fill: string): HTMLCanvasElement {
    const id = `${this.config.scene}|${fill}`;
    const cached = this.bitmapCache.get(id);
    if (cached) return cached;
    let grid = this.gridCache.get(this.config.scene);
    if (!grid) {
      grid = new Planar2LinkArm(1.0, 0.8, STEPPER_SCENES[this.config.scene].obstacles).cspaceGrid(200);
      this.gridCache.set(this.config.scene, grid);
    }
    const n = grid.n;
    const bitmap = document.createElement("canvas");
    bitmap.width = n;
    bitmap.height = n;
    const bctx = bitmap.getContext("2d");
    if (bctx) {
      bctx.fillStyle = fill;
      for (let row = 0; row < n; row++) {
        for (let col = 0; col < n; col++) {
          // row = theta2 (bottom to top on screen), col = theta1.
          if (grid.occupied[row * n + col]) bctx.fillRect(col, n - 1 - row, 1, 1);
        }
      }
    }
    this.bitmapCache.set(id, bitmap);
    return bitmap;
  }
}

export function registerPlannerStepper(): void {
  if (typeof customElements !== "undefined" && !customElements.get("planner-stepper")) {
    customElements.define("planner-stepper", PlannerStepperElement);
  }
}
