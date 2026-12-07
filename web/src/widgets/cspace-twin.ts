import { CHAPTER01_PRESET } from "../core/index";
import { CircleObstacle, CSpaceGrid, Planar2LinkArm, Vec2, wrapToPi } from "../core/planar2link";
import { Announcer, followPageScheme, SR_ONLY_CSS } from "./page-theme";

type DragTarget =
  | { kind: "none" }
  | { kind: "obstacle"; index: number; offsetX: number; offsetY: number }
  | { kind: "elbow" }
  | { kind: "ee" }
  | { kind: "cspace" };

const STYLES = `
  :host {
    display: block;
    font-family: system-ui, -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;
    color: var(--cw-fg, #1e293b);
    --cw-bg: #ffffff;
    --cw-surface: #f8fafc;
    --cw-border: #cbd5e1;
    --cw-muted: #475569;
    --cw-grid: rgba(100, 116, 139, 0.18);
    --cw-safe: #0072b2;
    --cw-hit: #d55e00;
    --cw-accent: #0072b2;
    --cw-safe-text: #005f94;   /* badge text: >= 4.5:1 on its tinted background */
    --cw-hit-text: #a54700;
    margin: 1.25rem 0;
  }
  /* Dark mode: data-dark is mirrored from the page by followPageScheme(); the host-context() selector is Chromium-only. */
  :host([data-dark]) {
    --cw-fg: #e2e8f0;
    --cw-bg: #1e2129;
    --cw-surface: #262a35;
    --cw-border: #3f4756;
    --cw-muted: #94a3b8;
    --cw-grid: rgba(148, 163, 184, 0.22);
    --cw-safe: #38bdf8;
    --cw-hit: #fb923c;
    --cw-accent: #38bdf8;
    --cw-safe-text: #38bdf8;
    --cw-hit-text: #fb923c;
  }
  .card {
    background: var(--cw-bg);
    border: 1px solid var(--cw-border);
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
  .badge.safe {
    color: var(--cw-safe-text);
    border-color: var(--cw-safe);
    background: rgba(0, 114, 178, 0.1);
  }
  .badge.hit {
    color: var(--cw-hit-text);
    border-color: var(--cw-hit);
    background: rgba(213, 94, 0, 0.14);
  }
  .panels {
    display: grid;
    grid-template-columns: repeat(auto-fit, minmax(260px, 1fr));
    gap: 12px;
  }
  .panel {
    background: var(--cw-surface);
    border: 1px solid var(--cw-border);
    border-radius: 8px;
    padding: 8px;
  }
  .panel-label {
    font-size: 0.78rem;
    font-weight: 600;
    color: var(--cw-muted);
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
    background: var(--cw-bg);
    touch-action: none;
    cursor: crosshair;
  }
  .controls {
    display: grid;
    grid-template-columns: repeat(auto-fit, minmax(180px, 1fr));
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
    accent-color: var(--cw-accent);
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
  button {
    font: inherit;
    font-size: 0.82rem;
    font-weight: 600;
    padding: 6px 11px;
    border-radius: 6px;
    border: 1px solid var(--cw-border);
    background: var(--cw-surface);
    color: var(--cw-fg);
    cursor: pointer;
  }
  button:hover {
    border-color: var(--cw-accent);
  }
  button:focus-visible,
  input[type="range"]:focus-visible,
  canvas:focus-visible {
    outline: 2px solid var(--cw-accent);
    outline-offset: 2px;
  }
  .readout {
    margin-top: 10px;
    padding: 7px 10px;
    border-radius: 6px;
    background: var(--cw-surface);
    border: 1px solid var(--cw-border);
    font-size: 0.8rem;
    font-variant-numeric: tabular-nums;
    display: flex;
    flex-wrap: wrap;
    gap: 8px 16px;
    color: var(--cw-muted);
  }
  .prompt {
    margin-top: 10px;
    padding: 8px 10px;
    border-left: 3px solid var(--cw-accent);
    background: var(--cw-surface);
    border-radius: 0 6px 6px 0;
    font-size: 0.82rem;
    line-height: 1.45;
  }
  .hint {
    margin: 8px 0 0;
    font-size: 0.78rem;
    color: var(--cw-muted);
  }
  kbd {
    font: inherit;
    font-weight: 600;
    padding: 0 4px;
    border: 1px solid var(--cw-border);
    border-radius: 4px;
  }
  ${SR_ONLY_CSS}
  @media (prefers-reduced-motion: reduce) {
    * { transition: none !important; animation: none !important; }
  }
`;

const BaseElement: typeof HTMLElement =
  typeof HTMLElement !== "undefined" ? HTMLElement : (class {} as typeof HTMLElement);

export class CSpaceTwinElement extends BaseElement {
  static observedAttributes = ["data-preset", "data-q"];

  private root: ShadowRoot;
  private arm: Planar2LinkArm;
  private q: Vec2;
  private grid: CSpaceGrid;
  private gridDirty = true;
  private rafPending = false;
  private rafId: number | null = null;
  private drag: DragTarget = { kind: "none" };
  private hoveredObs = -1;
  private selectedObs = -1; // obstacle moved by the arrow keys (O selects, Esc releases)
  private lastHit: boolean | null = null;
  private announcer!: Announcer;
  private stopTheme: () => void = () => {};

  private wsCanvas!: HTMLCanvasElement;
  private csCanvas!: HTMLCanvasElement;
  private csBufferCanvas: HTMLCanvasElement;
  private csImageData: ImageData | null = null;

  private theta1Slider!: HTMLInputElement;
  private theta2Slider!: HTMLInputElement;
  private radiusSlider!: HTMLInputElement;
  private theta1Val!: HTMLElement;
  private theta2Val!: HTMLElement;
  private radiusVal!: HTMLElement;
  private statusBadge!: HTMLElement;
  private readoutEl!: HTMLElement;

  constructor() {
    super();
    this.root = this.attachShadow({ mode: "open" });
    this.arm = new Planar2LinkArm(
      CHAPTER01_PRESET.l1,
      CHAPTER01_PRESET.l2,
      CHAPTER01_PRESET.obstacles,
    );
    this.q = [...CHAPTER01_PRESET.q];
    this.grid = this.arm.cspaceGrid(180);
    this.csBufferCanvas = document.createElement("canvas");
    this.csBufferCanvas.width = this.grid.n;
    this.csBufferCanvas.height = this.grid.n;
    this.buildDom();
  }

  connectedCallback(): void {
    this.stopTheme = followPageScheme(this, () => this.scheduleRender(false));
    this.applyAttributes();
    this.scheduleRender(true);
  }

  disconnectedCallback(): void {
    this.stopTheme();
    this.announcer.cancel();
    if (this.rafId !== null) {
      cancelAnimationFrame(this.rafId);
      this.rafId = null;
      this.rafPending = false;
    }
  }

  attributeChangedCallback(): void {
    if (!this.isConnected) return;
    this.applyAttributes();
    this.scheduleRender(true);
  }

  private applyAttributes(): void {
    const qAttr = this.getAttribute("data-q");
    if (qAttr) {
      const parts = qAttr.split(",").map((s) => Number(s.trim()));
      if (parts.length === 2 && parts.every((v) => Number.isFinite(v))) {
        this.q = [wrapToPi(parts[0]), wrapToPi(parts[1])];
      }
    }
  }

  /** Expose current state cleanly for tests and debugging. */
  getState(): { q: Vec2; obstacles: CircleObstacle[]; inCollision: boolean } {
    return {
      q: [this.q[0], this.q[1]],
      obstacles: this.arm.obstacles.map((o) => ({ ...o })),
      inCollision: this.arm.inCollision(this.q),
    };
  }

  private buildDom(): void {
    this.root.innerHTML = `
      <style>${STYLES}</style>
      <div class="card" role="region" aria-label="Workspace and Configuration Space Interactive Twin">
        <div class="header">
          <span class="title">Interactive Twin: Drag Arm / Obstacles in W, Click Anywhere in C</span>
          <span class="badge safe" id="status-badge">FREE</span>
        </div>
        <div class="panels">
          <div class="panel">
            <div class="panel-label">
              <span>Workspace 𝒲 [m]</span>
              <span>Drag arm or circles</span>
            </div>
            <canvas id="ws-canvas" width="380" height="380" tabindex="0" role="application"
              aria-roledescription="interactive plot" aria-describedby="kbd-help"
              aria-label="Workspace: the 2-link arm and the circular obstacles. Drag the arm or an obstacle."></canvas>
          </div>
          <div class="panel">
            <div class="panel-label">
              <span>C-Space [-π, π]²</span>
              <span>Click or drag to pose arm</span>
            </div>
            <canvas id="cs-canvas" width="380" height="380" tabindex="0" role="application"
              aria-roledescription="interactive plot" aria-describedby="kbd-help"
              aria-label="C-space: joint angles that collide are shaded. Click or drag to pose the arm."></canvas>
          </div>
        </div>
        <p class="hint" id="kbd-help">Keyboard: focus a plot, then <kbd>←</kbd> <kbd>→</kbd> turn the shoulder θ₁ and
          <kbd>↑</kbd> <kbd>↓</kbd> the elbow θ₂ (<kbd>Shift</kbd>: bigger steps). In the workspace plot,
          <kbd>O</kbd> selects an obstacle so the arrows move it; <kbd>Esc</kbd> lets go.</p>
        <div class="controls">
          <label class="slider-row">
            <span class="slider-top"><span>θ₁ (shoulder)</span><strong id="t1-val"></strong></span>
            <input id="t1-slider" type="range" min="-3.1416" max="3.1416" step="0.01" aria-label="Shoulder angle theta 1 in radians">
          </label>
          <label class="slider-row">
            <span class="slider-top"><span>θ₂ (elbow)</span><strong id="t2-val"></strong></span>
            <input id="t2-slider" type="range" min="-3.1416" max="3.1416" step="0.01" aria-label="Elbow angle theta 2 in radians">
          </label>
          <label class="slider-row">
            <span class="slider-top"><span>Obstacle 1 radius</span><strong id="r1-val"></strong></span>
            <input id="r1-slider" type="range" min="0.05" max="0.50" step="0.01" aria-label="Obstacle 1 radius in meters">
          </label>
          <div class="actions">
            <button type="button" id="flip-btn" title="Switch to the opposite elbow-up/elbow-down IK solution">Flip elbow</button>
            <button type="button" id="hit-btn" title="Jump to a configuration where the forearm hits Obstacle 1">Test hit</button>
            <button type="button" id="reset-btn">Reset</button>
          </div>
        </div>
        <div class="readout" id="readout"></div>
        <p class="sr" id="announce" aria-live="polite"></p>
        <div class="prompt">
          <strong>Predict, then try:</strong> Drag <em>Obstacle 1</em> straight toward the black base at (0, 0).
          Predict whether all θ₁ values or all θ₂ values vanish first, then watch the orange C-obstacle sweep across the right plot.
        </div>
      </div>
    `;

    this.wsCanvas = this.root.getElementById("ws-canvas") as HTMLCanvasElement;
    this.csCanvas = this.root.getElementById("cs-canvas") as HTMLCanvasElement;
    this.theta1Slider = this.root.getElementById("t1-slider") as HTMLInputElement;
    this.theta2Slider = this.root.getElementById("t2-slider") as HTMLInputElement;
    this.radiusSlider = this.root.getElementById("r1-slider") as HTMLInputElement;
    this.theta1Val = this.root.getElementById("t1-val") as HTMLElement;
    this.theta2Val = this.root.getElementById("t2-val") as HTMLElement;
    this.radiusVal = this.root.getElementById("r1-val") as HTMLElement;
    this.statusBadge = this.root.getElementById("status-badge") as HTMLElement;
    this.readoutEl = this.root.getElementById("readout") as HTMLElement;
    this.announcer = new Announcer(this.root.getElementById("announce") as HTMLElement);

    this.bindEvents();
  }

  private bindEvents(): void {
    this.theta1Slider.addEventListener("input", () => {
      this.q[0] = Number(this.theta1Slider.value);
      this.scheduleRender(false);
    });
    this.theta2Slider.addEventListener("input", () => {
      this.q[1] = Number(this.theta2Slider.value);
      this.scheduleRender(false);
    });
    this.radiusSlider.addEventListener("input", () => {
      this.arm.obstacles[0].r = Number(this.radiusSlider.value);
      this.scheduleRender(true);
    });

    this.root.getElementById("flip-btn")!.addEventListener("click", () => {
      const { ee } = this.arm.fk(this.q);
      const sols = this.arm.ik(ee[0], ee[1]);
      if (sols.length === 2) {
        const d0 = Math.hypot(sols[0][0] - this.q[0], sols[0][1] - this.q[1]);
        const d1 = Math.hypot(sols[1][0] - this.q[0], sols[1][1] - this.q[1]);
        this.q = d0 < d1 ? sols[1] : sols[0];
        this.scheduleRender(false);
      }
    });

    this.root.getElementById("hit-btn")!.addEventListener("click", () => {
      this.q = [0.85, -0.55];
      this.scheduleRender(false);
    });

    this.root.getElementById("reset-btn")!.addEventListener("click", () => {
      this.arm.obstacles = CHAPTER01_PRESET.obstacles.map((o) => ({ ...o }));
      this.q = [...CHAPTER01_PRESET.q];
      this.selectedObs = -1;
      this.scheduleRender(true);
    });

    // Workspace pointer interactions
    this.wsCanvas.addEventListener("pointerdown", (e) => {
      const [wx, wy] = this.canvasToWorld(this.wsCanvas, e);
      // Priority 1: grab an obstacle
      for (let i = 0; i < this.arm.obstacles.length; i++) {
        const obs = this.arm.obstacles[i];
        if (Math.hypot(wx - obs.cx, wy - obs.cy) <= obs.r + 0.08) {
          this.drag = { kind: "obstacle", index: i, offsetX: obs.cx - wx, offsetY: obs.cy - wy };
          this.wsCanvas.setPointerCapture(e.pointerId);
          return;
        }
      }
      // Priority 2: grab elbow handle directly
      const { elbow } = this.arm.fk(this.q);
      if (Math.hypot(wx - elbow[0], wy - elbow[1]) <= 0.16) {
        this.drag = { kind: "elbow" };
      } else {
        this.drag = { kind: "ee" };
        this.q = this.arm.solveDragTarget(wx, wy, this.q);
      }
      this.wsCanvas.setPointerCapture(e.pointerId);
      this.scheduleRender(false);
    });

    this.wsCanvas.addEventListener("pointermove", (e) => {
      const [wx, wy] = this.canvasToWorld(this.wsCanvas, e);
      if (this.drag.kind === "none") {
        let hit = -1;
        for (let i = 0; i < this.arm.obstacles.length; i++) {
          const obs = this.arm.obstacles[i];
          if (Math.hypot(wx - obs.cx, wy - obs.cy) <= obs.r + 0.08) {
            hit = i;
            break;
          }
        }
        if (hit !== this.hoveredObs) {
          this.hoveredObs = hit;
          this.wsCanvas.style.cursor = hit >= 0 ? "grab" : "crosshair";
          this.scheduleRender(false);
        }
        return;
      }

      if (this.drag.kind === "obstacle") {
        const obs = this.arm.obstacles[this.drag.index];
        obs.cx = Math.max(-1.85, Math.min(1.85, wx + this.drag.offsetX));
        obs.cy = Math.max(-1.85, Math.min(1.85, wy + this.drag.offsetY));
        this.wsCanvas.style.cursor = "grabbing";
        this.scheduleRender(true);
      } else if (this.drag.kind === "elbow") {
        this.q = [wrapToPi(Math.atan2(wy, wx)), this.q[1]];
        this.scheduleRender(false);
      } else if (this.drag.kind === "ee") {
        this.q = this.arm.solveDragTarget(wx, wy, this.q);
        this.scheduleRender(false);
      }
    });

    const endWsDrag = () => {
      this.drag = { kind: "none" };
      this.wsCanvas.style.cursor = this.hoveredObs >= 0 ? "grab" : "crosshair";
    };
    this.wsCanvas.addEventListener("pointerup", endWsDrag);
    this.wsCanvas.addEventListener("pointercancel", endWsDrag);

    // C-space pointer interactions
    const poseFromCspaceEvent = (e: PointerEvent) => {
      const [t1, t2] = this.canvasToCspace(this.csCanvas, e);
      this.q = [Math.max(-Math.PI, Math.min(Math.PI, t1)), Math.max(-Math.PI, Math.min(Math.PI, t2))];
      this.scheduleRender(false);
    };
    this.csCanvas.addEventListener("pointerdown", (e) => {
      this.drag = { kind: "cspace" };
      this.csCanvas.setPointerCapture(e.pointerId);
      poseFromCspaceEvent(e);
    });
    this.csCanvas.addEventListener("pointermove", (e) => {
      if (this.drag.kind === "cspace") poseFromCspaceEvent(e);
    });
    const endCsDrag = () => {
      this.drag = { kind: "none" };
    };
    this.csCanvas.addEventListener("pointerup", endCsDrag);
    this.csCanvas.addEventListener("pointercancel", endCsDrag);

    // Keyboard: everything the pointer can do. Arrows pose the arm (θ₁ left/right, θ₂ up/down) on both plots;
    // in the workspace plot, O selects an obstacle so the arrows move it instead, and Esc releases it.
    const ARROWS: Record<string, Vec2> = { ArrowLeft: [-1, 0], ArrowRight: [1, 0], ArrowDown: [0, -1], ArrowUp: [0, 1] };
    const onKey = (e: KeyboardEvent, inWorkspace: boolean) => {
      const n = this.arm.obstacles.length;
      if (inWorkspace && (e.key === "o" || e.key === "O")) {
        this.selectedObs = this.selectedObs + 1 < n ? this.selectedObs + 1 : -1;
        this.announcer.sayNow(this.selectedObs >= 0
          ? `${this.obstacleName(this.selectedObs)} selected. Arrow keys move it, Escape lets go.`
          : "No obstacle selected. Arrow keys move the arm.");
      } else if (inWorkspace && e.key === "Escape" && this.selectedObs >= 0) {
        this.announcer.sayNow(`${this.obstacleName(this.selectedObs)} released. Arrow keys move the arm.`);
        this.selectedObs = -1;
      } else if (e.key in ARROWS) {
        const [dx, dy] = ARROWS[e.key];
        if (inWorkspace && this.selectedObs >= 0) {
          const obs = this.arm.obstacles[this.selectedObs];
          const step = e.shiftKey ? 0.15 : 0.05; // metres
          obs.cx = Math.max(-1.85, Math.min(1.85, obs.cx + dx * step));
          obs.cy = Math.max(-1.85, Math.min(1.85, obs.cy + dy * step));
          this.announcer.say(`${this.obstacleName(this.selectedObs)} at (${obs.cx.toFixed(2)}, ${obs.cy.toFixed(2)}) m.`);
          this.scheduleRender(true);
        } else {
          const step = e.shiftKey ? 0.15 : 0.05; // radians
          this.q = [wrapToPi(this.q[0] + dx * step), wrapToPi(this.q[1] + dy * step)];
        }
      } else {
        return;
      }
      e.preventDefault();
      this.scheduleRender(false);
    };
    this.wsCanvas.addEventListener("keydown", (e) => onKey(e, true));
    this.csCanvas.addEventListener("keydown", (e) => onKey(e, false));
  }

  private obstacleName(i: number): string {
    return this.arm.obstacles[i]?.label ?? `Obstacle ${i + 1}`;
  }

  private canvasToWorld(canvas: HTMLCanvasElement, e: PointerEvent): Vec2 {
    const rect = canvas.getBoundingClientRect();
    const nx = (e.clientX - rect.left) / rect.width;
    const ny = (e.clientY - rect.top) / rect.height;
    const lim = 2.0;
    return [-lim + nx * 2 * lim, lim - ny * 2 * lim];
  }

  private canvasToCspace(canvas: HTMLCanvasElement, e: PointerEvent): Vec2 {
    const rect = canvas.getBoundingClientRect();
    const nx = (e.clientX - rect.left) / rect.width;
    const ny = (e.clientY - rect.top) / rect.height;
    return [-Math.PI + nx * 2 * Math.PI, Math.PI - ny * 2 * Math.PI];
  }

  private scheduleRender(recomputeGrid: boolean): void {
    if (recomputeGrid) this.gridDirty = true;
    if (this.rafPending) return;
    this.rafPending = true;
    this.rafId = requestAnimationFrame(() => {
      this.rafPending = false;
      this.rafId = null;
      this.render();
    });
  }

  private getThemeColors() {
    const style = getComputedStyle(this);
    const get = (name: string, fallback: string) => style.getPropertyValue(name).trim() || fallback;
    return {
      bg: get("--cw-bg", "#ffffff"),
      fg: get("--cw-fg", "#1e293b"),
      muted: get("--cw-muted", "#475569"),
      grid: get("--cw-grid", "rgba(100,116,139,0.18)"),
      safe: get("--cw-safe", "#0072b2"),
      hit: get("--cw-hit", "#d55e00"),
    };
  }

  private render(): void {
    if (this.gridDirty) {
      this.grid = this.arm.cspaceGrid(180);
      this.gridDirty = false;
      this.paintCSpaceBitmap();
    }

    const inHit = this.arm.inCollision(this.q);
    const clearance = this.arm.minClearance(this.q);
    const { elbow, ee } = this.arm.fk(this.q);
    const palette = this.getThemeColors();

    this.drawWorkspace(palette, inHit, elbow, ee);
    this.drawCSpace(palette, inHit);

    // Sync sliders & accessible live readout
    this.theta1Slider.value = this.q[0].toFixed(4);
    this.theta2Slider.value = this.q[1].toFixed(4);
    this.radiusSlider.value = this.arm.obstacles[0].r.toFixed(2);
    this.theta1Val.textContent = `${this.q[0].toFixed(2)} rad`;
    this.theta2Val.textContent = `${this.q[1].toFixed(2)} rad`;
    this.radiusVal.textContent = `${this.arm.obstacles[0].r.toFixed(2)} m`;

    this.statusBadge.textContent = inHit ? "✕ IN C-OBS (COLLISION)" : "● IN C-FREE";

    // Screen readers hear the verdict when it changes (once the motion settles), not every frame of a drag.
    const verdict = inHit
      ? "Collision: the arm is inside a C-obstacle."
      : `Free: clearance ${clearance.toFixed(2)} metres.`;
    if (this.lastHit === null) this.announcer.prime(verdict);
    else if (inHit !== this.lastHit) this.announcer.say(verdict);
    this.lastHit = inHit;
    this.statusBadge.className = `badge ${inHit ? "hit" : "safe"}`;

    this.readoutEl.innerHTML =
      `<span><strong>q</strong> = (${this.q[0].toFixed(2)}, ${this.q[1].toFixed(2)}) rad</span>` +
      `<span><strong>EE</strong> = (${ee[0].toFixed(2)}, ${ee[1].toFixed(2)}) m</span>` +
      `<span><strong>Clearance</strong> = ${clearance >= 0 ? "+" : ""}${clearance.toFixed(3)} m</span>` +
      `<span><strong>Obs 1</strong> = (${this.arm.obstacles[0].cx.toFixed(2)}, ${this.arm.obstacles[0].cy.toFixed(2)})</span>`;
  }

  private drawWorkspace(
    palette: ReturnType<CSpaceTwinElement["getThemeColors"]>,
    inHit: boolean,
    elbow: Vec2,
    ee: Vec2,
  ): void {
    const ctx = this.wsCanvas.getContext("2d");
    if (!ctx) return;
    const W = this.wsCanvas.width;
    const H = this.wsCanvas.height;
    const lim = 2.0;
    const toPx = (x: number, y: number): Vec2 => [
      ((x + lim) / (2 * lim)) * W,
      ((lim - y) / (2 * lim)) * H,
    ];
    const scaleR = (r: number) => (r / (2 * lim)) * W;

    ctx.clearRect(0, 0, W, H);
    ctx.fillStyle = palette.bg;
    ctx.fillRect(0, 0, W, H);

    // Grid & axes
    ctx.strokeStyle = palette.grid;
    ctx.lineWidth = 1;
    for (let g = -1.5; g <= 1.5; g += 0.5) {
      const [px, py] = toPx(g, g);
      ctx.beginPath();
      ctx.moveTo(px, 0);
      ctx.lineTo(px, H);
      ctx.stroke();
      ctx.beginPath();
      ctx.moveTo(0, py);
      ctx.lineTo(W, py);
      ctx.stroke();
    }

    // Reach rings
    const [ox, oy] = toPx(0, 0);
    ctx.save();
    ctx.setLineDash([5, 5]);
    ctx.strokeStyle = palette.muted;
    ctx.globalAlpha = 0.5;
    for (const r of [this.arm.l1 + this.arm.l2, Math.abs(this.arm.l1 - this.arm.l2)]) {
      ctx.beginPath();
      ctx.arc(ox, oy, scaleR(r), 0, 2 * Math.PI);
      ctx.stroke();
    }
    ctx.restore();

    // Obstacles
    this.arm.obstacles.forEach((obs, i) => {
      const [cx, cy] = toPx(obs.cx, obs.cy);
      const pr = scaleR(obs.r);
      ctx.beginPath();
      ctx.arc(cx, cy, pr, 0, 2 * Math.PI);
      ctx.fillStyle = "rgba(213, 94, 0, 0.28)";
      ctx.fill();
      ctx.lineWidth = this.hoveredObs === i || this.selectedObs === i ? 3 : 1.8;
      ctx.strokeStyle = palette.hit;
      ctx.stroke();
      if (this.selectedObs === i) {
        // Keyboard selection ring, so sighted keyboard users see which obstacle the arrows move.
        ctx.save();
        ctx.setLineDash([4, 3]);
        ctx.lineWidth = 2;
        ctx.strokeStyle = palette.fg;
        ctx.beginPath();
        ctx.arc(cx, cy, pr + 6, 0, 2 * Math.PI);
        ctx.stroke();
        ctx.restore();
      }

      ctx.fillStyle = palette.fg;
      ctx.font = "600 11px system-ui, sans-serif";
      ctx.textAlign = "center";
      ctx.fillText(obs.label ?? `Obs ${i + 1}`, cx, cy + 4);
    });

    // Arm segments
    const [ex, ey] = toPx(elbow[0], elbow[1]);
    const [gx, gy] = toPx(ee[0], ee[1]);
    const armCol = inHit ? palette.hit : palette.safe;
    ctx.lineCap = "round";
    ctx.lineJoin = "round";
    ctx.strokeStyle = armCol;
    ctx.lineWidth = 7;
    ctx.beginPath();
    ctx.moveTo(ox, oy);
    ctx.lineTo(ex, ey);
    ctx.lineTo(gx, gy);
    ctx.stroke();

    // Base square, elbow & EE handles
    ctx.fillStyle = palette.fg;
    ctx.fillRect(ox - 6, oy - 6, 12, 12);

    ctx.fillStyle = palette.bg;
    ctx.strokeStyle = armCol;
    ctx.lineWidth = 3;
    for (const [jx, jy, rad] of [[ex, ey, 6], [gx, gy, 7]] as const) {
      ctx.beginPath();
      ctx.arc(jx, jy, rad, 0, 2 * Math.PI);
      ctx.fill();
      ctx.stroke();
    }
  }

  private paintCSpaceBitmap(): void {
    const bctx = this.csBufferCanvas.getContext("2d");
    if (!bctx) return;
    const n = this.grid.n;
    if (!this.csImageData || this.csImageData.width !== n) {
      this.csImageData = bctx.createImageData(n, n);
    }
    const data = this.csImageData.data;
    const occ = this.grid.occupied;
    for (let r = 0; r < n; r++) {
      // Canvas Y grows downward; invert row so top is +pi and bottom is -pi
      const srcRow = n - 1 - r;
      for (let c = 0; c < n; c++) {
        const hit = occ[srcRow * n + c] === 1;
        const idx = (r * n + c) * 4;
        if (hit) {
          data[idx] = 213;
          data[idx + 1] = 94;
          data[idx + 2] = 0;
          data[idx + 3] = 115;
        } else {
          data[idx] = 0;
          data[idx + 1] = 0;
          data[idx + 2] = 0;
          data[idx + 3] = 0;
        }
      }
    }
    bctx.putImageData(this.csImageData, 0, 0);
  }

  private drawCSpace(
    palette: ReturnType<CSpaceTwinElement["getThemeColors"]>,
    inHit: boolean,
  ): void {
    const ctx = this.csCanvas.getContext("2d");
    if (!ctx) return;
    const W = this.csCanvas.width;
    const H = this.csCanvas.height;

    ctx.clearRect(0, 0, W, H);
    ctx.fillStyle = palette.bg;
    ctx.fillRect(0, 0, W, H);

    // Draw live C-obstacle bitmap
    ctx.drawImage(this.csBufferCanvas, 0, 0, W, H);

    // Zero crosshairs
    ctx.strokeStyle = palette.grid;
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(W / 2, 0);
    ctx.lineTo(W / 2, H);
    ctx.moveTo(0, H / 2);
    ctx.lineTo(W, H / 2);
    ctx.stroke();

    // Axis ticks (-pi, 0, +pi)
    ctx.fillStyle = palette.muted;
    ctx.font = "11px system-ui, sans-serif";
    ctx.textAlign = "left";
    ctx.fillText("θ₁: -π", 6, H - 6);
    ctx.textAlign = "right";
    ctx.fillText("+π", W - 6, H - 6);
    ctx.textAlign = "left";
    ctx.fillText("θ₂: +π", 6, 14);

    // Current configuration marker
    const px = ((this.q[0] + Math.PI) / (2 * Math.PI)) * W;
    const py = ((Math.PI - this.q[1]) / (2 * Math.PI)) * H;
    ctx.strokeStyle = palette.grid;
    ctx.setLineDash([4, 4]);
    ctx.beginPath();
    ctx.moveTo(px, 0);
    ctx.lineTo(px, H);
    ctx.moveTo(0, py);
    ctx.lineTo(W, py);
    ctx.stroke();
    ctx.setLineDash([]);

    if (inHit) {
      ctx.strokeStyle = palette.hit;
      ctx.lineWidth = 3;
      const s = 7;
      ctx.beginPath();
      ctx.moveTo(px - s, py - s);
      ctx.lineTo(px + s, py + s);
      ctx.moveTo(px + s, py - s);
      ctx.lineTo(px - s, py + s);
      ctx.stroke();
    } else {
      ctx.beginPath();
      ctx.arc(px, py, 7, 0, 2 * Math.PI);
      ctx.fillStyle = palette.safe;
      ctx.fill();
      ctx.lineWidth = 2;
      ctx.strokeStyle = palette.bg;
      ctx.stroke();
    }
  }
}

export function registerCSpaceTwin(): void {
  if (typeof customElements !== "undefined" && !customElements.get("cspace-twin")) {
    customElements.define("cspace-twin", CSpaceTwinElement);
  }
}
