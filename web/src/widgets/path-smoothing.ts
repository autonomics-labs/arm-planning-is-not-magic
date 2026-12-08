import { CircleObstacle, CSpaceGrid, Planar2LinkArm, Vec2, wrapToPi } from "../core/planar2link";
import {
  isPathClear,
  planJaggedRrt,
  SMOOTHING_PRESETS,
  SmoothingPreset,
  smoothPath,
  SmoothPathResult,
} from "../core/smoothing";
import {
  armPx, clearCanvas, cObstacleBitmap, cross, disk, drawGrid, focusRing, polyline, SquareView, squareView, wrapMarkers,
  strokePath,
} from "./canvas-kit";
import { Announcer, prefersReducedMotion, sliderRow, themeColors, WIDGET_CSS } from "./page-theme";
import { arrowNudge, define, ownEntry, Widget } from "./widget";

type DragMode =
  | { kind: "none" }
  | { kind: "obstacle"; index: number; offsetX: number; offsetY: number }
  | { kind: "cspace" };

const STYLES = `
  ${WIDGET_CSS}
  :host { --ps-raw: #64748b; --w-cobs: rgba(213, 94, 0, 0.2824); }
  :host([data-dark]) { --ps-raw: #94a3b8; --w-cobs: rgba(251, 146, 60, 0.2824); }
  .legend {
    display: flex;
    flex-wrap: wrap;
    gap: 6px 14px;
    font-size: 0.78rem;
    color: var(--w-muted);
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
  .controls { grid-template-columns: repeat(auto-fit, minmax(200px, 1fr)); }
  .readout {
    padding: 8px 10px;
    display: grid;
    grid-template-columns: repeat(auto-fit, minmax(180px, 1fr));
    gap: 6px 14px;
  }
  .readout b {
    color: var(--w-fg);
  }
`;

/**
 * RRT budget while an obstacle is being dragged. The search is seeded, so a run capped at 600 iterations returns
 * exactly the path the full run would (it stops at the same iteration); it only gives up sooner. 600 iterations
 * cover >99.5% of the solvable obstacle placements we sampled (both presets), and a failing search costs ~5 ms
 * instead of ~20-40 ms, so dragging stays at 60 fps. The full search runs when the obstacle is released.
 */
const DRAG_RRT_MAX_ITERS = 600;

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

export class PathSmoothingElement extends Widget {
  static observedAttributes = [
    "data-preset",
    "data-shortcut-iterations",
    "data-rrt-seed",
    "data-shortcut-seed",
  ];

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

  private playRafId: number | null = null;
  private lastPlayTs = 0;
  private drag: DragMode = { kind: "none" };
  private selectedObs = -1; // obstacle the arrow keys move (O selects, Esc releases)
  private announcer!: Announcer;

  private wsCanvas!: HTMLCanvasElement;
  private csCanvas!: HTMLCanvasElement;
  private csBufferCanvas: HTMLCanvasElement;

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
    this.csBufferCanvas = document.createElement("canvas");
    this.loadPreset("chapter06");
    this.buildDom();
    this.recomputePlanAndSmooth();
  }

  protected refresh(): void {
    this.applyAttributes();
    this.syncControls();
    this.recomputePlanAndSmooth();
    this.scheduleRender();
  }

  protected themeChanged(): void {
    this.gridDirty = true; // repaint the C-obstacles in the new colour
    this.scheduleRender();
  }

  protected stop(): void {
    this.announcer.cancel();
    this.stopPlayback();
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
    const p = ownEntry(SMOOTHING_PRESETS, id) ?? SMOOTHING_PRESETS.chapter06;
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
  }

  private applyAttributes(): void {
    const attrPreset = this.getAttribute("data-preset");
    if (attrPreset && ownEntry(SMOOTHING_PRESETS, attrPreset) && attrPreset !== this.presetId) {
      this.loadPreset(attrPreset);
    }
    const iters = this.numAttr("data-shortcut-iterations");
    if (iters !== null) this.shortcutIterations = clamp(Math.round(iters), 0, 80);
    const rrtSeed = this.numAttr("data-rrt-seed");
    if (rrtSeed !== null) this.rrtSeed = Math.max(0, Math.round(rrtSeed));
    const shortcutSeed = this.numAttr("data-shortcut-seed");
    if (shortcutSeed !== null) this.shortcutSeed = Math.max(0, Math.round(shortcutSeed));
  }

  private buildDom(): void {
    this.root.innerHTML = `
      <style>${STYLES}</style>
      <div class="card" role="region" aria-label="Path smoothing: shortcutting, spline fitting and polyline fallback">
        <div class="header">
          <div class="title">Path smoothing: shortcutting, B-spline &amp; collision fallback</div>
          <span class="badge hit" id="status-badge">POLYLINE FALLBACK</span>
        </div>
        <div class="legend">
          <span class="legend-item"><span class="swatch dashed" style="color:var(--ps-raw)"></span>Raw RRT (before)</span>
          <span class="legend-item"><span class="swatch" style="background:var(--w-safe)"></span>Checked B-spline</span>
          <span class="legend-item"><span class="swatch" style="background:var(--w-ok)"></span>Polyline fallback</span>
          <span class="legend-item"><span class="swatch dashed" style="color:var(--w-hit)"></span>Rejected spline + hits (✕)</span>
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
          ${sliderRow("iters", "Shortcut iterations", "Shortcut iterations", "0", "80", "1")}
          ${sliderRow("progress", "Arm path progress s", "Arm progress along path", "0", "1", "0.01")}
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
    // a screen reader speaks the value with its unit, not a bare number
    this.itersSlider.setAttribute("aria-valuetext", `${this.shortcutIterations} shortcut iterations`);
    this.progressSlider.setAttribute("aria-valuetext", `${Math.round(this.progress * 100)} percent along the path`);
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

  private updateReadout(): void {
    const res = this.result;
    if (!res) {
      this.announcer.sayOnChange("none", "No path: the planner found no route. Move an obstacle or try a new seed.");
      this.statusBadge.className = "badge hit";
      this.statusBadge.textContent = this.dragNeedsFinalPlan
        ? "NO PATH YET (full search on release)"
        : "NO RRT PATH (drag obstacle clear)";
      this.readoutEl.innerHTML = `<span><b>RRT failed</b> on seed ${this.rrtSeed} — move obstacle or click New RRT seed.</span>`;
      return;
    }

    if (!res.fallbackValid) {
      this.announcer.sayOnChange("blocked", "Path blocked: it needs a new plan.");
      this.statusBadge.className = "badge hit";
      this.statusBadge.textContent = "PATH BLOCKED (re-plan needed)";
    } else if (res.usedFallback) {
      this.announcer.sayOnChange("fallback", "Polyline fallback: the spline hit an obstacle, so the straight segments are used.");
      this.statusBadge.className = "badge hit";
      this.statusBadge.textContent = "POLYLINE FALLBACK (spline hit C_obs)";
    } else {
      this.announcer.sayOnChange("spline", "Spline valid: the smooth path is collision-free.");
      this.statusBadge.className = "badge safe";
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
      const world = this.wsView().fromEvent(e);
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
      const world = this.wsView().fromEvent(e);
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
    this.wsCanvas.addEventListener("keydown", (e) => {
      const n = this.arm.obstacles.length;
      const nudge = arrowNudge(e); // metres
      if (e.key === "o" || e.key === "O") {
        this.selectedObs = this.selectedObs + 1 < n ? this.selectedObs + 1 : -1;
        this.announcer.sayNow(this.selectedObs >= 0
          ? `Obstacle ${this.selectedObs + 1} selected. Arrow keys move it, Escape lets go.`
          : "No obstacle selected.");
      } else if (e.key === "Escape" && this.selectedObs >= 0) {
        this.announcer.sayNow(`Obstacle ${this.selectedObs + 1} released.`);
        this.selectedObs = -1;
      } else if (nudge && this.selectedObs >= 0) {
        const obs = this.arm.obstacles[this.selectedObs];
        obs.cx = clamp(obs.cx + nudge[0], -1.75, 1.75);
        obs.cy = clamp(obs.cy + nudge[1], -1.75, 1.75);
        this.gridRecomputePending = true;
        this.planDirty = true;
      } else {
        return;
      }
      e.preventDefault();
      this.scheduleRender();
    });
    this.csCanvas.addEventListener("keydown", (e) => {
      const nudge = arrowNudge(e); // radians
      if (e.key === "Escape" && this.qHover !== null) {
        this.qHover = null;
      } else if (nudge) {
        const res = this.result;
        const from = this.qHover ?? (res ? samplePathAt(res.finalPath, this.progress) : this.qStart);
        this.qHover = [wrapToPi(from[0] + nudge[0]), wrapToPi(from[1] + nudge[1])];
        this.announcer.say(this.arm.inCollision(this.qHover) ? "Probe in collision." : "Probe free.");
      } else {
        return;
      }
      e.preventDefault();
      this.scheduleRender();
    });
  }

  /** Workspace plot: the arm's reach plus a margin, in metres. */
  private wsView(): SquareView {
    return squareView(this.wsCanvas, this.arm.l1 + this.arm.l2 + 0.22);
  }

  /** Pointer to a C-space probe, clamped to the plot. */
  private canvasToCSpace(e: PointerEvent): Vec2 {
    const [t1, t2] = squareView(this.csCanvas, Math.PI).fromEvent(e);
    return [wrapToPi(clamp(t1, -Math.PI, Math.PI)), wrapToPi(clamp(t2, -Math.PI, Math.PI))];
  }

  private scheduleRender(): void {
    this.requestFrame(() => {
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

  private sizeCanvas(canvas: HTMLCanvasElement): CanvasRenderingContext2D | null {
    const dpr = typeof window !== "undefined" ? Math.min(window.devicePixelRatio || 1, 2) : 1;
    const cssWidth = canvas.clientWidth || 320;
    const px = Math.round(cssWidth * dpr);
    if (canvas.width !== px || canvas.height !== px) {
      canvas.width = px;
      canvas.height = px;
    }
    const ctx = canvas.getContext("2d");
    ctx?.setTransform(1, 0, 0, 1, 0, 0);
    return ctx;
  }

  private render(): void {
    this.renderWorkspace();
    this.renderCSpace();
  }

  private renderWorkspace(): void {
    const ctx = this.sizeCanvas(this.wsCanvas);
    if (!ctx) return;
    const view = this.wsView();
    const c = themeColors(this);
    clearCanvas(ctx);

    // Subtle grid & reachable boundary
    drawGrid(ctx, view, [-1, 0, 1], c.grid);
    const [ox, oy] = view.toPx(0, 0);
    ctx.beginPath();
    ctx.setLineDash([4, 4]);
    ctx.arc(ox, oy, view.scale(this.arm.l1 + this.arm.l2), 0, Math.PI * 2);
    ctx.stroke();
    ctx.setLineDash([]);

    // Workspace traces of raw RRT vs final path (the end effector along each)
    const res = this.result;
    const eeTrace = (path: readonly Vec2[]) => path.map((q) => view.toPx(...this.arm.fk(q).ee));
    if (res) {
      strokePath(ctx, eeTrace(res.rawPath), c.css("--ps-raw"), 1.5, [4, 4]);
      strokePath(ctx, eeTrace(res.finalPath), res.usedFallback ? c.ok : c.safe, 2.6);
      if (res.usedFallback) strokePath(ctx, eeTrace(res.splinePath), c.hit, 1.6, [5, 4]);
    }

    // Obstacles
    this.arm.obstacles.forEach((obs, i) => {
      const [cx, cy] = view.toPx(obs.cx, obs.cy);
      const rPx = view.scale(obs.r);
      // Keyboard selection ring, so sighted keyboard users see which obstacle the arrows move.
      if (i === this.selectedObs) focusRing(ctx, cx, cy, rPx + 6, c.fg);
      disk(ctx, cx, cy, rPx, "rgba(213, 94, 0, 0.22)", c.hit);
    });

    // Current arm pose (hover override or scrubbed along finalPath)
    const qPose: Vec2 =
      this.qHover ?? (res ? samplePathAt(res.finalPath, this.progress) : this.qStart);
    const arm = armPx(view, this.arm.fk(qPose));
    const armColor = this.arm.inCollision(qPose) ? c.hit : res?.usedFallback ? c.ok : c.safe;

    ctx.lineCap = "round";
    ctx.lineJoin = "round";
    ctx.strokeStyle = armColor;
    ctx.lineWidth = 7;
    polyline(ctx, arm);
    arm.forEach(([x, y], i) => disk(ctx, x, y, [5, 4.5, 5.5][i], "#ffffff", armColor));
  }

  private renderCSpace(): void {
    const ctx = this.sizeCanvas(this.csCanvas);
    if (!ctx) return;
    const view = squareView(this.csCanvas, Math.PI);
    const toPx = (q: Vec2): Vec2 => view.toPx(...q);
    const c = themeColors(this);

    if (this.gridDirty) {
      cObstacleBitmap(this.grid, c.cobs, this.csBufferCanvas);
      this.gridDirty = false;
    }
    clearCanvas(ctx);
    ctx.drawImage(this.csBufferCanvas, 0, 0, this.csCanvas.width, this.csCanvas.height);
    wrapMarkers(ctx, view, this.grid, c.cobs);
    drawGrid(ctx, view, [-Math.PI / 2, 0, Math.PI / 2], c.grid);

    const res = this.result;
    if (res) {
      // 1. Before: raw jagged RRT path
      const rawColor = c.css("--ps-raw");
      strokePath(ctx, res.rawPath.map(toPx), rawColor, 1.8, [5, 4], true);
      for (const wp of res.rawPath) disk(ctx, ...toPx(wp), 2.5, rawColor);

      // 2. Shortcut polyline (always drawn lightly when spline succeeded; highlighted when fallback!)
      const splineColor = c.safe;
      const fallbackColor = c.ok;
      const hitColor = c.hit;

      if (res.usedFallback) {
        // Highlight rejected spline (dashed vermilion) + X markers on colliding samples
        strokePath(ctx, res.splinePath.map(toPx), hitColor, 2.4, [6, 4], true);
        // Highlight piecewise-linear fallback (solid emerald)
        strokePath(ctx, res.finalPath.map(toPx), fallbackColor, 3.2, [], true);
        ctx.strokeStyle = hitColor;
        ctx.lineWidth = 2.2;
        for (const hit of res.splineHits) cross(ctx, ...toPx(hit), 4);
      } else {
        // Light shortcut chords + bold solid collision-checked spline
        strokePath(ctx, res.shortcutPath.map(toPx), fallbackColor, 1.5, [2, 3], true);
        strokePath(ctx, res.splinePath.map(toPx), splineColor, 3.2, [], true);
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
      disk(ctx, ...toPx(qPose), 5.5, this.arm.inCollision(qPose) ? hitColor : "#facc15", "#0f172a");
    }

    // Start (green circle) & Goal (vermilion diamond)
    disk(ctx, ...toPx(this.qStart), 5.5, "#009e73", "#ffffff", 1.8);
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
}

export const registerPathSmoothing = define("path-smoothing", PathSmoothingElement);
