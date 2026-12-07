import { CircleObstacle, CSpaceGrid, Planar2LinkArm, Vec2, wrapToPi } from "../core/planar2link";
import {
  isPathClear,
  planJaggedRrt,
  SMOOTHING_PRESETS,
  SmoothingPreset,
  smoothPath,
  SmoothPathResult,
} from "../core/smoothing";
import { Announcer, followPageScheme, prefersReducedMotion, SR_ONLY_CSS } from "./page-theme";

type DragMode =
  | { kind: "none" }
  | { kind: "obstacle"; index: number; offsetX: number; offsetY: number }
  | { kind: "cspace" };

const STYLES = `
  :host {
    display: block;
    font-family: system-ui, -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;
    color: var(--ps-fg, #1e293b);
    --ps-bg: #ffffff;
    --ps-surface: #f8fafc;
    --ps-border: #cbd5e1;
    --ps-muted: #475569;
    --ps-grid: rgba(100, 116, 139, 0.18);
    --ps-raw: #64748b;
    --ps-spline: #0072b2;
    --ps-fallback: #009e73;
    --ps-hit: #d55e00;
    --ps-accent: #0072b2;
    --ps-spline-text: #005f94;   /* badge text: >= 4.5:1 on its tinted background */
    --ps-hit-text: #a54700;
    margin: 1.25rem 0;
  }
  /* Dark mode: data-dark is mirrored from the page by followPageScheme(); the host-context() selector is Chromium-only. */
  :host([data-dark]) {
    --ps-fg: #e2e8f0;
    --ps-bg: #1e2129;
    --ps-surface: #262a35;
    --ps-border: #3f4756;
    --ps-muted: #94a3b8;
    --ps-grid: rgba(148, 163, 184, 0.22);
    --ps-raw: #94a3b8;
    --ps-spline: #38bdf8;
    --ps-fallback: #34d399;
    --ps-hit: #fb923c;
    --ps-accent: #38bdf8;
    --ps-spline-text: #38bdf8;
    --ps-hit-text: #fb923c;
  }
  .card {
    background: var(--ps-bg);
    border: 1px solid var(--ps-border);
    border-radius: 10px;
    padding: 14px 16px;
    box-shadow: 0 2px 8px rgba(15, 23, 42, 0.06);
  }
  .header {
    display: flex;
    flex-wrap: wrap;
    justify-content: space-between;
    align-items: center;
    gap: 8px;
    margin-bottom: 10px;
  }
  .title {
    font-weight: 700;
    font-size: 0.98rem;
  }
  .badge {
    font-size: 0.78rem;
    font-weight: 700;
    padding: 3px 10px;
    border-radius: 999px;
    letter-spacing: 0.02em;
    border: 1.5px solid transparent;
  }
  .badge.spline {
    color: var(--ps-spline-text);
    border-color: var(--ps-spline);
    background: rgba(0, 114, 178, 0.12);
  }
  .badge.fallback {
    color: var(--ps-hit-text);
    border-color: var(--ps-hit);
    background: rgba(213, 94, 0, 0.14);
  }
  .legend {
    display: flex;
    flex-wrap: wrap;
    gap: 6px 14px;
    font-size: 0.78rem;
    color: var(--ps-muted);
    margin-bottom: 8px;
  }
  .legend-item {
    display: inline-flex;
    align-items: center;
    gap: 5px;
  }
  .swatch {
    display: inline-block;
    width: 18px;
    height: 3px;
    border-radius: 2px;
  }
  .swatch.dashed {
    background: repeating-linear-gradient(
      90deg,
      currentColor 0,
      currentColor 4px,
      transparent 4px,
      transparent 7px
    );
    height: 2px;
  }
  .panels {
    display: grid;
    grid-template-columns: repeat(auto-fit, minmax(260px, 1fr));
    gap: 12px;
  }
  .panel {
    background: var(--ps-surface);
    border: 1px solid var(--ps-border);
    border-radius: 8px;
    padding: 8px;
  }
  .panel-label {
    font-size: 0.78rem;
    font-weight: 600;
    color: var(--ps-muted);
    margin-bottom: 6px;
    display: flex;
    justify-content: space-between;
    gap: 8px;
    flex-wrap: wrap;
  }
  .panel-label span {
    white-space: nowrap;
  }
  canvas {
    width: 100%;
    aspect-ratio: 1 / 1;
    display: block;
    border-radius: 6px;
    background: var(--ps-bg);
    touch-action: none;
    cursor: crosshair;
  }
  .controls {
    display: grid;
    grid-template-columns: repeat(auto-fit, minmax(200px, 1fr));
    gap: 10px 14px;
    margin-top: 12px;
    align-items: center;
  }
  .slider-row {
    display: flex;
    flex-direction: column;
    gap: 3px;
    font-size: 0.82rem;
  }
  .slider-top {
    display: flex;
    justify-content: space-between;
    font-variant-numeric: tabular-nums;
  }
  input[type="range"] {
    width: 100%;
    min-height: 24px;   /* WCAG 2.5.8 target size */
    accent-color: var(--ps-accent);
    cursor: pointer;
  }
  /* Touch screens: vertical swipes over a plot scroll the page instead of trapping it. */
  @media (pointer: coarse) {
    canvas { touch-action: pan-y; }
    input[type="range"] { min-height: 32px; }
  }
  .actions {
    display: flex;
    flex-wrap: wrap;
    gap: 8px;
    align-items: center;
  }
  button, select {
    font: inherit;
    font-size: 0.82rem;
    font-weight: 600;
    padding: 6px 10px;
    border-radius: 6px;
    border: 1px solid var(--ps-border);
    background: var(--ps-surface);
    color: var(--ps-fg);
    cursor: pointer;
  }
  button:hover, select:hover {
    border-color: var(--ps-accent);
  }
  button:focus-visible,
  select:focus-visible,
  input[type="range"]:focus-visible,
  canvas:focus-visible {
    outline: 2px solid var(--ps-accent);
    outline-offset: 2px;
  }
  .readout {
    margin-top: 10px;
    padding: 8px 10px;
    border-radius: 6px;
    background: var(--ps-surface);
    border: 1px solid var(--ps-border);
    font-size: 0.8rem;
    font-variant-numeric: tabular-nums;
    display: grid;
    grid-template-columns: repeat(auto-fit, minmax(180px, 1fr));
    gap: 6px 14px;
    color: var(--ps-muted);
  }
  .readout b {
    color: var(--ps-fg);
  }
  .prompt {
    margin-top: 10px;
    padding: 8px 10px;
    border-left: 3px solid var(--ps-accent);
    background: var(--ps-surface);
    border-radius: 0 6px 6px 0;
    font-size: 0.82rem;
    line-height: 1.45;
  }
  .hint {
    margin: 8px 0 0;
    font-size: 0.78rem;
    color: var(--ps-muted);
  }
  kbd {
    font: inherit;
    font-weight: 600;
    padding: 0 4px;
    border: 1px solid var(--ps-border);
    border-radius: 4px;
  }
  ${SR_ONLY_CSS}
  @media (prefers-reduced-motion: reduce) {
    * { transition: none !important; animation: none !important; }
  }
`;

/**
 * RRT budget while an obstacle is being dragged. The search is seeded, so a run capped at 600 iterations returns
 * exactly the path the full run would (it stops at the same iteration); it only gives up sooner. 600 iterations
 * cover >99.5% of the solvable obstacle placements we sampled (both presets), and a failing search costs ~5 ms
 * instead of ~20-40 ms, so dragging stays at 60 fps. The full search runs when the obstacle is released.
 */
const DRAG_RRT_MAX_ITERS = 600;

const BaseElement: typeof HTMLElement =
  typeof HTMLElement !== "undefined" ? HTMLElement : (class {} as typeof HTMLElement);

function clamp(v: number, lo: number, hi: number): number {
  return Math.max(lo, Math.min(hi, v));
}

function samplePathAt(path: readonly Vec2[], s: number): Vec2 {
  if (path.length === 0) return [0, 0];
  if (path.length === 1) return [path[0][0], path[0][1]];
  const clamped = clamp(s, 0, 1);
  const segLens: number[] = [];
  let total = 0;
  for (let i = 0; i < path.length - 1; i++) {
    const len = Math.hypot(path[i + 1][0] - path[i][0], path[i + 1][1] - path[i][1]);
    segLens.push(len);
    total += len;
  }
  if (total <= 1e-12) return [path[0][0], path[0][1]];
  let target = clamped * total;
  for (let i = 0; i < segLens.length; i++) {
    if (target <= segLens[i] || i === segLens.length - 1) {
      const alpha = segLens[i] > 1e-12 ? target / segLens[i] : 0;
      return [
        path[i][0] + alpha * (path[i + 1][0] - path[i][0]),
        path[i][1] + alpha * (path[i + 1][1] - path[i][1]),
      ];
    }
    target -= segLens[i];
  }
  const last = path[path.length - 1];
  return [last[0], last[1]];
}

export class PathSmoothingElement extends BaseElement {
  static observedAttributes = [
    "data-preset",
    "data-shortcut-iterations",
    "data-rrt-seed",
    "data-shortcut-seed",
  ];

  private root: ShadowRoot;
  private presetId = "chapter06";
  private preset: SmoothingPreset = SMOOTHING_PRESETS.chapter06;
  private arm!: Planar2LinkArm;
  private qStart!: Vec2;
  private qGoal!: Vec2;
  private rrtSeed = 1;
  private shortcutSeed = 42;
  private shortcutIterations = 0;
  private progress = 0.45;
  private playing = false;
  private qHover: Vec2 | null = null;

  private grid!: CSpaceGrid;
  private gridDirty = true;
  private gridRecomputePending = false;
  private planDirty = false;
  private dragNeedsFinalPlan = false;
  private rawPath: Vec2[] | null = null;
  private result: SmoothPathResult | null = null;

  private rafRenderPending = false;
  private renderRafId: number | null = null;
  private playRafId: number | null = null;
  private lastPlayTs = 0;
  private drag: DragMode = { kind: "none" };
  private selectedObs = -1; // obstacle the arrow keys move (O selects, Esc releases)
  private lastVerdict: string | null = null;
  private announcer!: Announcer;
  private stopTheme: () => void = () => {};

  private wsCanvas!: HTMLCanvasElement;
  private csCanvas!: HTMLCanvasElement;
  private csBufferCanvas: HTMLCanvasElement;
  private csImageData: ImageData | null = null;

  private itersSlider!: HTMLInputElement;
  private itersVal!: HTMLElement;
  private progressSlider!: HTMLInputElement;
  private progressVal!: HTMLElement;
  private presetSelect!: HTMLSelectElement;
  private playBtn!: HTMLButtonElement;
  private statusBadge!: HTMLElement;
  private readoutEl!: HTMLElement;

  constructor() {
    super();
    this.root = this.attachShadow({ mode: "open" });
    this.csBufferCanvas = document.createElement("canvas");
    this.loadPreset("chapter06");
    this.buildDom();
    this.recomputePlanAndSmooth();
  }

  connectedCallback(): void {
    this.stopTheme = followPageScheme(this, () => this.scheduleRender());
    this.applyAttributes();
    this.syncControls();
    this.recomputePlanAndSmooth();
    this.scheduleRender();
  }

  disconnectedCallback(): void {
    this.stopTheme();
    this.announcer.cancel();
    this.stopPlayback();
    if (this.renderRafId !== null) {
      cancelAnimationFrame(this.renderRafId);
      this.renderRafId = null;
    }
    this.rafRenderPending = false;
  }

  attributeChangedCallback(): void {
    if (!this.isConnected) return;
    this.applyAttributes();
    this.syncControls();
    this.recomputePlanAndSmooth();
    this.scheduleRender();
  }

  /** Expose current smoothing state for vitest assertions and debugging. */
  getState(): {
    preset: string;
    shortcutIterations: number;
    rrtSeed: number;
    shortcutSeed: number;
    progress: number;
    obstacles: CircleObstacle[];
    rawPath: Vec2[] | null;
    result: SmoothPathResult | null;
  } {
    return {
      preset: this.presetId,
      shortcutIterations: this.shortcutIterations,
      rrtSeed: this.rrtSeed,
      shortcutSeed: this.shortcutSeed,
      progress: this.progress,
      obstacles: this.arm.obstacles.map((o) => ({ ...o })),
      rawPath: this.rawPath ? this.rawPath.map((q) => [q[0], q[1]] as Vec2) : null,
      result: this.result,
    };
  }

  private loadPreset(id: string): void {
    const p = SMOOTHING_PRESETS[id] ?? SMOOTHING_PRESETS.chapter06;
    this.presetId = p.id;
    this.preset = p;
    this.arm = new Planar2LinkArm(p.l1, p.l2, p.obstacles);
    this.qStart = [p.qStart[0], p.qStart[1]];
    this.qGoal = [p.qGoal[0], p.qGoal[1]];
    this.rrtSeed = p.rrtSeed;
    this.shortcutSeed = p.shortcutSeed;
    this.shortcutIterations = p.shortcutIterations;
    this.grid = this.arm.cspaceGrid(180);
    this.gridDirty = true;
    this.csBufferCanvas.width = this.grid.n;
    this.csBufferCanvas.height = this.grid.n;
  }

  private applyAttributes(): void {
    const attrPreset = this.getAttribute("data-preset");
    if (attrPreset && SMOOTHING_PRESETS[attrPreset] && attrPreset !== this.presetId) {
      this.loadPreset(attrPreset);
    }
    const iterAttr = this.getAttribute("data-shortcut-iterations");
    if (iterAttr !== null) {
      const n = Number(iterAttr);
      if (Number.isFinite(n)) this.shortcutIterations = clamp(Math.round(n), 0, 80);
    }
    const rrtAttr = this.getAttribute("data-rrt-seed");
    if (rrtAttr !== null) {
      const n = Number(rrtAttr);
      if (Number.isFinite(n)) this.rrtSeed = Math.max(0, Math.round(n));
    }
    const scAttr = this.getAttribute("data-shortcut-seed");
    if (scAttr !== null) {
      const n = Number(scAttr);
      if (Number.isFinite(n)) this.shortcutSeed = Math.max(0, Math.round(n));
    }
  }

  private buildDom(): void {
    this.root.innerHTML = `
      <style>${STYLES}</style>
      <div class="card" role="region" aria-label="Path smoothing: shortcutting, spline fitting and polyline fallback">
        <div class="header">
          <div class="title">Path smoothing: shortcutting, B-spline &amp; collision fallback</div>
          <span class="badge fallback" id="status-badge">POLYLINE FALLBACK</span>
        </div>
        <div class="legend">
          <span class="legend-item"><span class="swatch dashed" style="color:var(--ps-raw)"></span>Raw RRT (before)</span>
          <span class="legend-item"><span class="swatch" style="background:var(--ps-spline)"></span>Checked B-spline</span>
          <span class="legend-item"><span class="swatch" style="background:var(--ps-fallback)"></span>Polyline fallback</span>
          <span class="legend-item"><span class="swatch dashed" style="color:var(--ps-hit)"></span>Rejected spline + hits (✕)</span>
        </div>
        <div class="panels">
          <div class="panel">
            <div class="panel-label">
              <span>Workspace 𝒲 [m]</span>
              <span>Drag obstacles · Scrub arm</span>
            </div>
            <canvas id="ws-canvas" tabindex="0" role="application" aria-roledescription="interactive plot"
              aria-describedby="kbd-help"
              aria-label="Workspace: the 2-link arm along its path, the raw and smoothed paths, and the disk obstacles. Drag an obstacle."></canvas>
          </div>
          <div class="panel">
            <div class="panel-label">
              <span>C-Space [-π, π]²</span>
              <span>Before vs After · Fallback highlighted</span>
            </div>
            <canvas id="cs-canvas" tabindex="0" role="application" aria-roledescription="interactive plot"
              aria-describedby="kbd-help"
              aria-label="C-space: C-obstacles, the raw RRT path, shortcut waypoints, and the spline or fallback path. Click to probe a configuration."></canvas>
          </div>
        </div>
        <p class="hint" id="kbd-help">Keyboard: in the workspace plot, <kbd>O</kbd> selects an obstacle and the arrows
          move it (<kbd>Shift</kbd>: bigger steps, <kbd>Esc</kbd> lets go). In the C-space plot the arrows move a probe
          configuration; <kbd>Esc</kbd> returns to the arm.</p>
        <div class="controls">
          <div class="slider-row">
            <div class="slider-top">
              <label for="iters-slider">Shortcut iterations</label>
              <strong id="iters-val">0</strong>
            </div>
            <input id="iters-slider" type="range" min="0" max="80" step="1" value="0" aria-label="Shortcut iterations">
          </div>
          <div class="slider-row">
            <div class="slider-top">
              <label for="progress-slider">Arm path progress s</label>
              <strong id="progress-val">0.45</strong>
            </div>
            <input id="progress-slider" type="range" min="0" max="1" step="0.01" value="0.45" aria-label="Arm progress along path">
          </div>
          <div class="actions">
            <select id="preset-select" aria-label="Smoothing scene preset">
              <option value="chapter06">Ch 06 two disks</option>
              <option value="narrow_passage">Narrow passage</option>
            </select>
            <button type="button" id="play-btn">Play arm</button>
            <button type="button" id="seed-btn">New RRT seed</button>
            <button type="button" id="reset-btn">Reset</button>
          </div>
        </div>
        <div class="readout" id="readout"></div>
        <p class="sr" id="announce" aria-live="polite"></p>
        <div class="prompt">
          <b>Predict, then try:</b> at <b>0 shortcut iterations</b>, fitting a B-spline through the jagged RRT path
          overshoots into <i>C_obs</i>, so the re-check rejects it and falls back to the piecewise-linear polyline.
          Slide <b>Shortcut iterations</b> up to 20: watch redundant waypoints vanish, path length drop, and the spline turn valid.
        </div>
      </div>
    `;

    this.wsCanvas = this.root.getElementById("ws-canvas") as HTMLCanvasElement;
    this.csCanvas = this.root.getElementById("cs-canvas") as HTMLCanvasElement;
    this.itersSlider = this.root.getElementById("iters-slider") as HTMLInputElement;
    this.itersVal = this.root.getElementById("iters-val") as HTMLElement;
    this.progressSlider = this.root.getElementById("progress-slider") as HTMLInputElement;
    this.progressVal = this.root.getElementById("progress-val") as HTMLElement;
    this.presetSelect = this.root.getElementById("preset-select") as HTMLSelectElement;
    this.playBtn = this.root.getElementById("play-btn") as HTMLButtonElement;
    this.statusBadge = this.root.getElementById("status-badge") as HTMLElement;
    this.readoutEl = this.root.getElementById("readout") as HTMLElement;
    this.announcer = new Announcer(this.root.getElementById("announce") as HTMLElement);

    this.itersSlider.addEventListener("input", () => {
      this.shortcutIterations = clamp(Math.round(Number(this.itersSlider.value)), 0, 80);
      this.syncControls();
      this.recomputeSmoothOnly();
      this.scheduleRender();
    });

    this.progressSlider.addEventListener("input", () => {
      this.progress = clamp(Number(this.progressSlider.value), 0, 1);
      this.qHover = null;
      this.syncControls();
      this.scheduleRender();
    });

    this.presetSelect.addEventListener("change", () => {
      this.stopPlayback();
      this.qHover = null;
      this.loadPreset(this.presetSelect.value);
      this.syncControls();
      this.recomputePlanAndSmooth();
      this.scheduleRender();
    });

    this.playBtn.addEventListener("click", () => {
      if (this.playing) this.stopPlayback();
      else this.startPlayback();
    });

    (this.root.getElementById("seed-btn") as HTMLButtonElement).addEventListener("click", () => {
      this.rrtSeed = (this.rrtSeed % 97) + 1;
      this.qHover = null;
      this.recomputePlanAndSmooth();
      this.scheduleRender();
    });

    (this.root.getElementById("reset-btn") as HTMLButtonElement).addEventListener("click", () => {
      this.stopPlayback();
      this.qHover = null;
      this.progress = 0.45;
      this.loadPreset(this.presetId);
      this.syncControls();
      this.recomputePlanAndSmooth();
      this.scheduleRender();
    });

    this.attachPointerHandlers();
  }

  private syncControls(): void {
    this.itersSlider.value = String(this.shortcutIterations);
    this.itersVal.textContent = String(this.shortcutIterations);
    this.progressSlider.value = this.progress.toFixed(2);
    this.progressVal.textContent = this.progress.toFixed(2);
    this.presetSelect.value = this.presetId;
  }

  private recomputePlanAndSmooth(maxIters = this.preset.rrtMaxIters): void {
    this.rawPath = planJaggedRrt(this.arm, this.qStart, this.qGoal, {
      stepSize: this.preset.rrtStepSize,
      edgeStep: this.preset.rrtEdgeStep,
      goalBias: this.preset.rrtGoalBias,
      maxIters,
      seed: this.rrtSeed,
    });
    this.recomputeSmoothOnly();
  }

  private recomputeSmoothOnly(): void {
    if (!this.rawPath || this.rawPath.length === 0) {
      this.result = null;
      this.updateReadout();
      return;
    }
    this.result = smoothPath(this.rawPath, this.arm, {
      shortcutIterations: this.shortcutIterations,
      splinePoints: this.preset.splinePoints,
      stepSize: this.preset.stepSize,
      shortcutSeed: this.shortcutSeed,
    });
    this.updateReadout();
  }

  /** Screen readers hear the verdict when it changes (once things settle), not every frame of a drag. */
  private announceVerdict(kind: string, message: string): void {
    if (this.lastVerdict === null) this.announcer.prime(message);
    else if (kind !== this.lastVerdict) this.announcer.say(message);
    this.lastVerdict = kind;
  }

  private updateReadout(): void {
    const res = this.result;
    if (!res) {
      this.announceVerdict("none", "No path: the planner found no route. Move an obstacle or try a new seed.");
      this.statusBadge.className = "badge fallback";
      this.statusBadge.textContent = this.dragNeedsFinalPlan
        ? "NO PATH YET (full search on release)"
        : "NO RRT PATH (drag obstacle clear)";
      this.readoutEl.innerHTML = `<span><b>RRT failed</b> on seed ${this.rrtSeed} — move obstacle or click New RRT seed.</span>`;
      return;
    }

    if (!res.fallbackValid) {
      this.announceVerdict("blocked", "Path blocked: it needs a new plan.");
      this.statusBadge.className = "badge fallback";
      this.statusBadge.textContent = "PATH BLOCKED (re-plan needed)";
    } else if (res.usedFallback) {
      this.announceVerdict("fallback", "Polyline fallback: the spline hit an obstacle, so the straight segments are used.");
      this.statusBadge.className = "badge fallback";
      this.statusBadge.textContent = "POLYLINE FALLBACK (spline hit C_obs)";
    } else {
      this.announceVerdict("spline", "Spline valid: the smooth path is collision-free.");
      this.statusBadge.className = "badge spline";
      this.statusBadge.textContent = "SPLINE VALID (C_free)";
    }

    const pctSaved =
      res.lengths.raw > 1e-9 ? ((1 - res.lengths.final / res.lengths.raw) * 100).toFixed(1) : "0.0";
    const modeLabel = res.usedFallback
      ? `Polyline fallback (${res.finalPath.length} pts)`
      : `Checked spline (${res.finalPath.length} pts)`;

    this.readoutEl.innerHTML = `
      <span><b>Before (RRT #${this.rrtSeed}):</b> ${res.rawPath.length} wpts · ${res.lengths.raw.toFixed(2)} rad · max turn ${res.maxTurnDeg.raw.toFixed(0)}°</span>
      <span><b>Shortcut (${this.shortcutIterations} iters):</b> ${res.shortcutPath.length} wpts · ${res.lengths.shortcut.toFixed(2)} rad</span>
      <span><b>Output:</b> ${modeLabel} · ${res.lengths.final.toFixed(2)} rad (${pctSaved}% shorter) · max turn ${res.maxTurnDeg.final.toFixed(0)}°</span>
      <span><b>Collision checks:</b> ${res.collisionChecks.shortcut} shortcut + ${res.collisionChecks.splineValidation} spline${res.collisionChecks.fallbackValidation > 0 ? ` + ${res.collisionChecks.fallbackValidation} fallback` : ""} = <b>${res.collisionChecks.total}</b></span>
    `;
  }

  private startPlayback(): void {
    if (this.playing) return;
    this.playing = true;
    this.playBtn.textContent = "Pause";
    this.lastPlayTs = performance.now();
    // With "reduce motion" on, play one pass from start to goal and stop, instead of looping forever.
    const onePass = prefersReducedMotion();
    if (onePass && this.progress >= 0.999) this.progress = 0;
    const tick = (now: number) => {
      if (!this.playing) return;
      const dt = Math.min(0.05, Math.max(0, (now - this.lastPlayTs) / 1000));
      this.lastPlayTs = now;
      const next = this.progress + dt * 0.28;
      if (onePass && next >= 1) {
        this.progress = 1;
        this.qHover = null;
        this.syncControls();
        this.render();
        this.stopPlayback();
        return;
      }
      this.progress = next % 1.0;
      this.qHover = null;
      this.syncControls();
      this.render();
      this.playRafId = requestAnimationFrame(tick);
    };
    this.playRafId = requestAnimationFrame(tick);
  }

  private stopPlayback(): void {
    this.playing = false;
    this.playBtn.textContent = "Play arm";
    if (this.playRafId !== null) {
      cancelAnimationFrame(this.playRafId);
      this.playRafId = null;
    }
  }

  private attachPointerHandlers(): void {
    this.wsCanvas.addEventListener("pointerdown", (e) => {
      const world = this.canvasToWorld(e);
      let hitIdx = -1;
      let bestDist = Infinity;
      for (let i = 0; i < this.arm.obstacles.length; i++) {
        const obs = this.arm.obstacles[i];
        const d = Math.hypot(world[0] - obs.cx, world[1] - obs.cy);
        if (d <= Math.max(obs.r + 0.14, 0.25) && d < bestDist) {
          bestDist = d;
          hitIdx = i;
        }
      }
      if (hitIdx >= 0) {
        const obs = this.arm.obstacles[hitIdx];
        this.drag = { kind: "obstacle", index: hitIdx, offsetX: obs.cx - world[0], offsetY: obs.cy - world[1] };
        this.wsCanvas.setPointerCapture(e.pointerId);
      }
    });

    this.wsCanvas.addEventListener("pointermove", (e) => {
      if (this.drag.kind !== "obstacle") return;
      const world = this.canvasToWorld(e);
      const obs = this.arm.obstacles[this.drag.index];
      obs.cx = clamp(world[0] + this.drag.offsetX, -1.75, 1.75);
      obs.cy = clamp(world[1] + this.drag.offsetY, -1.75, 1.75);
      this.gridRecomputePending = true;
      this.planDirty = true;
      this.scheduleRender();
    });

    const endWsDrag = (e: PointerEvent) => {
      if (this.drag.kind === "obstacle") {
        this.drag = { kind: "none" };
        if (this.wsCanvas.hasPointerCapture(e.pointerId)) {
          this.wsCanvas.releasePointerCapture(e.pointerId);
        }
        if (this.dragNeedsFinalPlan) {
          this.dragNeedsFinalPlan = false;
          this.planDirty = true;
          this.scheduleRender();
        }
      }
    };
    this.wsCanvas.addEventListener("pointerup", endWsDrag);
    this.wsCanvas.addEventListener("pointercancel", endWsDrag);

    this.csCanvas.addEventListener("pointerdown", (e) => {
      this.drag = { kind: "cspace" };
      this.qHover = this.canvasToCSpace(e);
      this.csCanvas.setPointerCapture(e.pointerId);
      this.scheduleRender();
    });

    this.csCanvas.addEventListener("pointermove", (e) => {
      if (this.drag.kind !== "cspace") return;
      this.qHover = this.canvasToCSpace(e);
      this.scheduleRender();
    });

    const endCsDrag = (e: PointerEvent) => {
      if (this.drag.kind === "cspace") {
        this.drag = { kind: "none" };
        if (this.csCanvas.hasPointerCapture(e.pointerId)) {
          this.csCanvas.releasePointerCapture(e.pointerId);
        }
      }
    };
    this.csCanvas.addEventListener("pointerup", endCsDrag);
    this.csCanvas.addEventListener("pointercancel", endCsDrag);

    // Keyboard: everything the pointer can do. Workspace: O selects an obstacle, arrows move it (a full re-plan
    // per step), Esc releases. C-space: arrows move a probe configuration, Esc returns to the arm on its path.
    const ARROWS: Record<string, Vec2> = { ArrowLeft: [-1, 0], ArrowRight: [1, 0], ArrowDown: [0, -1], ArrowUp: [0, 1] };
    this.wsCanvas.addEventListener("keydown", (e) => {
      const n = this.arm.obstacles.length;
      if (e.key === "o" || e.key === "O") {
        this.selectedObs = this.selectedObs + 1 < n ? this.selectedObs + 1 : -1;
        this.announcer.sayNow(this.selectedObs >= 0
          ? `Obstacle ${this.selectedObs + 1} selected. Arrow keys move it, Escape lets go.`
          : "No obstacle selected.");
      } else if (e.key === "Escape" && this.selectedObs >= 0) {
        this.announcer.sayNow(`Obstacle ${this.selectedObs + 1} released.`);
        this.selectedObs = -1;
      } else if (e.key in ARROWS && this.selectedObs >= 0) {
        const [dx, dy] = ARROWS[e.key];
        const step = e.shiftKey ? 0.15 : 0.05; // metres
        const obs = this.arm.obstacles[this.selectedObs];
        obs.cx = clamp(obs.cx + dx * step, -1.75, 1.75);
        obs.cy = clamp(obs.cy + dy * step, -1.75, 1.75);
        this.gridRecomputePending = true;
        this.planDirty = true;
      } else {
        return;
      }
      e.preventDefault();
      this.scheduleRender();
    });
    this.csCanvas.addEventListener("keydown", (e) => {
      if (e.key === "Escape" && this.qHover !== null) {
        this.qHover = null;
      } else if (e.key in ARROWS) {
        const [dx, dy] = ARROWS[e.key];
        const step = e.shiftKey ? 0.15 : 0.05; // radians
        const res = this.result;
        const from = this.qHover ?? (res ? samplePathAt(res.finalPath, this.progress) : this.qStart);
        this.qHover = [wrapToPi(from[0] + dx * step), wrapToPi(from[1] + dy * step)];
        this.announcer.say(this.arm.inCollision(this.qHover) ? "Probe in collision." : "Probe free.");
      } else {
        return;
      }
      e.preventDefault();
      this.scheduleRender();
    });
  }

  private canvasToWorld(e: PointerEvent): Vec2 {
    const rect = this.wsCanvas.getBoundingClientRect();
    const scale = this.arm.l1 + this.arm.l2 + 0.22;
    const nx = ((e.clientX - rect.left) / Math.max(1, rect.width)) * 2 - 1;
    const ny = 1 - ((e.clientY - rect.top) / Math.max(1, rect.height)) * 2;
    return [nx * scale, ny * scale];
  }

  private canvasToCSpace(e: PointerEvent): Vec2 {
    const rect = this.csCanvas.getBoundingClientRect();
    const u = clamp((e.clientX - rect.left) / Math.max(1, rect.width), 0, 1);
    const v = clamp(1 - (e.clientY - rect.top) / Math.max(1, rect.height), 0, 1);
    return [wrapToPi(-Math.PI + u * 2 * Math.PI), wrapToPi(-Math.PI + v * 2 * Math.PI)];
  }

  private scheduleRender(): void {
    if (this.rafRenderPending) return;
    this.rafRenderPending = true;
    this.renderRafId = requestAnimationFrame(() => {
      this.rafRenderPending = false;
      this.renderRafId = null;
      if (this.gridRecomputePending) {
        this.grid = this.arm.cspaceGrid(180);
        this.gridDirty = true;
        this.gridRecomputePending = false;
      }
      if (this.planDirty) {
        this.planDirty = false;
        const stillClear =
          this.rawPath !== null &&
          isPathClear(this.rawPath, (q) => this.arm.inCollision(q), this.preset.rrtEdgeStep);
        if (stillClear) {
          this.dragNeedsFinalPlan = false;
          this.recomputeSmoothOnly();
        } else if (this.drag.kind === "obstacle") {
          // Re-plan every frame of the drag, on a capped budget (see DRAG_RRT_MAX_ITERS).
          this.dragNeedsFinalPlan = true;
          this.recomputePlanAndSmooth(DRAG_RRT_MAX_ITERS);
          if (this.rawPath !== null) this.dragNeedsFinalPlan = false;
        } else {
          this.recomputePlanAndSmooth();
        }
      }
      this.render();
    });
  }

  private cssVar(name: string, fallback: string): string {
    const val = getComputedStyle(this).getPropertyValue(name).trim();
    return val || fallback;
  }

  private sizeCanvas(canvas: HTMLCanvasElement): { ctx: CanvasRenderingContext2D; size: number } | null {
    const dpr = typeof window !== "undefined" ? Math.min(window.devicePixelRatio || 1, 2) : 1;
    const cssWidth = canvas.clientWidth || 320;
    const px = Math.round(cssWidth * dpr);
    if (canvas.width !== px || canvas.height !== px) {
      canvas.width = px;
      canvas.height = px;
    }
    const ctx = canvas.getContext("2d");
    if (!ctx) return null;
    ctx.setTransform(1, 0, 0, 1, 0, 0);
    return { ctx, size: px };
  }

  private render(): void {
    this.renderWorkspace();
    this.renderCSpace();
  }

  private renderWorkspace(): void {
    const sized = this.sizeCanvas(this.wsCanvas);
    if (!sized) return;
    const { ctx, size } = sized;
    const reach = this.arm.l1 + this.arm.l2;
    const worldMax = reach + 0.22;
    const toPx = (wx: number, wy: number): Vec2 => [
      ((wx + worldMax) / (2 * worldMax)) * size,
      ((worldMax - wy) / (2 * worldMax)) * size,
    ];
    const pxPerMeter = size / (2 * worldMax);

    ctx.clearRect(0, 0, size, size);

    // Subtle grid & reachable boundary
    const gridColor = this.cssVar("--ps-grid", "rgba(100,116,139,0.2)");
    ctx.strokeStyle = gridColor;
    ctx.lineWidth = 1;
    for (const g of [-1, 0, 1]) {
      const [gx] = toPx(g, 0);
      const [, gy] = toPx(0, g);
      ctx.beginPath();
      ctx.moveTo(gx, 0);
      ctx.lineTo(gx, size);
      ctx.moveTo(0, gy);
      ctx.lineTo(size, gy);
      ctx.stroke();
    }

    const [ox, oy] = toPx(0, 0);
    ctx.beginPath();
    ctx.setLineDash([4, 4]);
    ctx.arc(ox, oy, reach * pxPerMeter, 0, Math.PI * 2);
    ctx.stroke();
    ctx.setLineDash([]);

    // Workspace traces of raw RRT vs final path
    const res = this.result;
    if (res) {
      this.drawWorkspaceTrace(ctx, res.rawPath, toPx, this.cssVar("--ps-raw", "#64748b"), 1.5, [4, 4]);
      const finalColor = res.usedFallback
        ? this.cssVar("--ps-fallback", "#009e73")
        : this.cssVar("--ps-spline", "#0072b2");
      this.drawWorkspaceTrace(ctx, res.finalPath, toPx, finalColor, 2.6, []);
      if (res.usedFallback) {
        this.drawWorkspaceTrace(ctx, res.splinePath, toPx, this.cssVar("--ps-hit", "#d55e00"), 1.6, [5, 4]);
      }
    }

    // Obstacles
    const hitColor = this.cssVar("--ps-hit", "#d55e00");
    this.arm.obstacles.forEach((obs, i) => {
      const [cx, cy] = toPx(obs.cx, obs.cy);
      const rPx = obs.r * pxPerMeter;
      if (i === this.selectedObs) {
        // Keyboard selection ring, so sighted keyboard users see which obstacle the arrows move.
        ctx.save();
        ctx.setLineDash([4, 3]);
        ctx.lineWidth = 2;
        ctx.strokeStyle = this.cssVar("--ps-fg", "#1e293b");
        ctx.beginPath();
        ctx.arc(cx, cy, rPx + 6, 0, Math.PI * 2);
        ctx.stroke();
        ctx.restore();
      }
      ctx.beginPath();
      ctx.arc(cx, cy, rPx, 0, Math.PI * 2);
      ctx.fillStyle = "rgba(213, 94, 0, 0.22)";
      ctx.fill();
      ctx.lineWidth = 2;
      ctx.strokeStyle = hitColor;
      ctx.stroke();
    });

    // Current arm pose (hover override or scrubbed along finalPath)
    const qPose: Vec2 =
      this.qHover ?? (res ? samplePathAt(res.finalPath, this.progress) : this.qStart);
    const pose = this.arm.fk(qPose);
    const inHit = this.arm.inCollision(qPose);
    const [bx, by] = toPx(pose.base[0], pose.base[1]);
    const [ex, ey] = toPx(pose.elbow[0], pose.elbow[1]);
    const [tx, ty] = toPx(pose.ee[0], pose.ee[1]);

    const armColor = inHit
      ? hitColor
      : res?.usedFallback
        ? this.cssVar("--ps-fallback", "#009e73")
        : this.cssVar("--ps-spline", "#0072b2");

    ctx.lineCap = "round";
    ctx.lineJoin = "round";
    ctx.strokeStyle = armColor;
    ctx.lineWidth = 7;
    ctx.beginPath();
    ctx.moveTo(bx, by);
    ctx.lineTo(ex, ey);
    ctx.lineTo(tx, ty);
    ctx.stroke();

    for (const [jx, jy, r] of [
      [bx, by, 5],
      [ex, ey, 4.5],
      [tx, ty, 5.5],
    ]) {
      ctx.beginPath();
      ctx.arc(jx, jy, r, 0, Math.PI * 2);
      ctx.fillStyle = "#ffffff";
      ctx.fill();
      ctx.lineWidth = 2;
      ctx.strokeStyle = armColor;
      ctx.stroke();
    }
  }

  private drawWorkspaceTrace(
    ctx: CanvasRenderingContext2D,
    path: readonly Vec2[],
    toPx: (x: number, y: number) => Vec2,
    color: string,
    width: number,
    dash: number[],
  ): void {
    if (path.length < 2) return;
    ctx.save();
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.setLineDash(dash);
    ctx.beginPath();
    for (let i = 0; i < path.length; i++) {
      const ee = this.arm.fk(path[i]).ee;
      const [px, py] = toPx(ee[0], ee[1]);
      if (i === 0) ctx.moveTo(px, py);
      else ctx.lineTo(px, py);
    }
    ctx.stroke();
    ctx.restore();
  }

  private renderCSpace(): void {
    const sized = this.sizeCanvas(this.csCanvas);
    if (!sized) return;
    const { ctx, size } = sized;

    // Update C-obstacle offscreen bitmap when dirty
    if (this.gridDirty) {
      const bctx = this.csBufferCanvas.getContext("2d");
      if (bctx) {
        const n = this.grid.n;
        if (!this.csImageData || this.csImageData.width !== n) {
          this.csImageData = bctx.createImageData(n, n);
        }
        const data = this.csImageData.data;
        for (let r = 0; r < n; r++) {
          // Flip vertically so +theta2 points upward
          const srcRow = n - 1 - r;
          for (let c = 0; c < n; c++) {
            const occ = this.grid.occupied[srcRow * n + c] === 1;
            const idx = (r * n + c) * 4;
            if (occ) {
              data[idx] = 213;
              data[idx + 1] = 94;
              data[idx + 2] = 0;
              data[idx + 3] = 72;
            } else {
              data[idx + 3] = 0;
            }
          }
        }
        bctx.putImageData(this.csImageData, 0, 0);
      }
      this.gridDirty = false;
    }

    ctx.clearRect(0, 0, size, size);
    ctx.drawImage(this.csBufferCanvas, 0, 0, size, size);

    const toPx = (q: Vec2): Vec2 => [
      ((q[0] + Math.PI) / (2 * Math.PI)) * size,
      ((Math.PI - q[1]) / (2 * Math.PI)) * size,
    ];

    // Grid lines at -pi/2, 0, +pi/2
    ctx.strokeStyle = this.cssVar("--ps-grid", "rgba(100,116,139,0.2)");
    ctx.lineWidth = 1;
    for (const tick of [-Math.PI / 2, 0, Math.PI / 2]) {
      const [gx] = toPx([tick, 0]);
      const [, gy] = toPx([0, tick]);
      ctx.beginPath();
      ctx.moveTo(gx, 0);
      ctx.lineTo(gx, size);
      ctx.moveTo(0, gy);
      ctx.lineTo(size, gy);
      ctx.stroke();
    }

    const res = this.result;
    if (res) {
      // 1. Before: raw jagged RRT path
      const rawColor = this.cssVar("--ps-raw", "#64748b");
      this.strokeCSpacePath(ctx, res.rawPath, toPx, rawColor, 1.8, [5, 4]);
      for (const wp of res.rawPath) {
        const [x, y] = toPx(wp);
        ctx.beginPath();
        ctx.arc(x, y, 2.5, 0, Math.PI * 2);
        ctx.fillStyle = rawColor;
        ctx.fill();
      }

      // 2. Shortcut polyline (always drawn lightly when spline succeeded; highlighted when fallback!)
      const splineColor = this.cssVar("--ps-spline", "#0072b2");
      const fallbackColor = this.cssVar("--ps-fallback", "#009e73");
      const hitColor = this.cssVar("--ps-hit", "#d55e00");

      if (res.usedFallback) {
        // Highlight rejected spline (dashed vermilion) + X markers on colliding samples
        this.strokeCSpacePath(ctx, res.splinePath, toPx, hitColor, 2.4, [6, 4]);
        // Highlight piecewise-linear fallback (solid emerald)
        this.strokeCSpacePath(ctx, res.finalPath, toPx, fallbackColor, 3.2, []);

        ctx.strokeStyle = hitColor;
        ctx.lineWidth = 2.2;
        for (const hit of res.splineHits) {
          const [hx, hy] = toPx(hit);
          const s = 4;
          ctx.beginPath();
          ctx.moveTo(hx - s, hy - s);
          ctx.lineTo(hx + s, hy + s);
          ctx.moveTo(hx - s, hy + s);
          ctx.lineTo(hx + s, hy - s);
          ctx.stroke();
        }
      } else {
        // Light shortcut chords + bold solid collision-checked spline
        this.strokeCSpacePath(ctx, res.shortcutPath, toPx, fallbackColor, 1.5, [2, 3]);
        this.strokeCSpacePath(ctx, res.splinePath, toPx, splineColor, 3.2, []);
      }

      // Shortcut retained waypoints (hollow squares)
      const wpColor = res.usedFallback ? fallbackColor : splineColor;
      for (const wp of res.shortcutPath) {
        const [x, y] = toPx(wp);
        ctx.fillStyle = "#ffffff";
        ctx.strokeStyle = wpColor;
        ctx.lineWidth = 2;
        ctx.fillRect(x - 3.5, y - 3.5, 7, 7);
        ctx.strokeRect(x - 3.5, y - 3.5, 7, 7);
      }

      // Current scrubbed / hovered configuration
      const qPose = this.qHover ?? samplePathAt(res.finalPath, this.progress);
      const [px, py] = toPx(qPose);
      ctx.beginPath();
      ctx.arc(px, py, 5.5, 0, Math.PI * 2);
      ctx.fillStyle = this.arm.inCollision(qPose) ? hitColor : "#facc15";
      ctx.fill();
      ctx.lineWidth = 2;
      ctx.strokeStyle = "#0f172a";
      ctx.stroke();
    }

    // Start (green circle) & Goal (vermilion diamond)
    const [sx, sy] = toPx(this.qStart);
    ctx.beginPath();
    ctx.arc(sx, sy, 5.5, 0, Math.PI * 2);
    ctx.fillStyle = "#009e73";
    ctx.fill();
    ctx.lineWidth = 1.8;
    ctx.strokeStyle = "#ffffff";
    ctx.stroke();

    const [gx, gy] = toPx(this.qGoal);
    ctx.beginPath();
    ctx.moveTo(gx, gy - 6.5);
    ctx.lineTo(gx + 6.5, gy);
    ctx.lineTo(gx, gy + 6.5);
    ctx.lineTo(gx - 6.5, gy);
    ctx.closePath();
    ctx.fillStyle = "#d55e00";
    ctx.fill();
    ctx.strokeStyle = "#ffffff";
    ctx.stroke();
  }

  private strokeCSpacePath(
    ctx: CanvasRenderingContext2D,
    path: readonly Vec2[],
    toPx: (q: Vec2) => Vec2,
    color: string,
    width: number,
    dash: number[],
  ): void {
    if (path.length < 2) return;
    ctx.save();
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.lineCap = "round";
    ctx.lineJoin = "round";
    ctx.setLineDash(dash);
    ctx.beginPath();
    for (let i = 0; i < path.length; i++) {
      const [px, py] = toPx(path[i]);
      if (i === 0) ctx.moveTo(px, py);
      else ctx.lineTo(px, py);
    }
    ctx.stroke();
    ctx.restore();
  }
}

export function registerPathSmoothing(): void {
  if (typeof customElements !== "undefined" && !customElements.get("path-smoothing")) {
    customElements.define("path-smoothing", PathSmoothingElement);
  }
}
