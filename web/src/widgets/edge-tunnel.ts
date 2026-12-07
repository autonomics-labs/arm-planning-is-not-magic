import {
  CHAPTER04_EDGE_PRESET,
  EdgeCheckOrder,
  EdgeEvaluation,
  evaluateEdgeTunnelling,
} from "../core/index";
import { CSpaceGrid, Planar2LinkArm, Vec2, wrapToPi } from "../core/planar2link";
import { Announcer, followPageScheme, SR_ONLY_CSS } from "./page-theme";

type DragMode =
  | { kind: "none" }
  | { kind: "qStart" }
  | { kind: "qGoal" }
  | { kind: "obstacle"; offsetX: number; offsetY: number };

const STYLES = `
  :host {
    display: block;
    font-family: system-ui, -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;
    color: var(--ew-fg, #1e293b);
    --ew-bg: #ffffff;
    --ew-surface: #f8fafc;
    --ew-border: #cbd5e1;
    --ew-muted: #475569;
    --ew-grid: rgba(100, 116, 139, 0.18);
    --ew-safe: #0072b2;
    --ew-hit: #d55e00;
    --ew-ok: #009e73;
    --ew-accent: #0072b2;
    --ew-hit-text: #a54700;    /* badge text: >= 4.5:1 on its tinted background */
    --ew-safe-text: #005f94;
    --ew-ok-text: #006b4e;
    margin: 1.25rem 0;
  }
  /* Dark mode: data-dark is mirrored from the page by followPageScheme(); the host-context() selector is Chromium-only. */
  :host([data-dark]) {
    --ew-fg: #e2e8f0;
    --ew-bg: #1e2129;
    --ew-surface: #262a35;
    --ew-border: #3f4756;
    --ew-muted: #94a3b8;
    --ew-grid: rgba(148, 163, 184, 0.22);
    --ew-safe: #38bdf8;
    --ew-hit: #fb923c;
    --ew-ok: #34d399;
    --ew-accent: #38bdf8;
    --ew-hit-text: #fb923c;
    --ew-safe-text: #38bdf8;
    --ew-ok-text: #34d399;
  }
  .card {
    background: var(--ew-bg);
    border: 1px solid var(--ew-border);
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
  .badge.tunnel {
    color: var(--ew-hit-text);
    border-color: var(--ew-hit);
    background: rgba(213, 94, 0, 0.15);
  }
  .badge.caught {
    color: var(--ew-safe-text);
    border-color: var(--ew-safe);
    background: rgba(0, 114, 178, 0.12);
  }
  .badge.clear {
    color: var(--ew-ok-text);
    border-color: var(--ew-ok);
    background: rgba(0, 158, 115, 0.12);
  }
  .panels {
    display: grid;
    grid-template-columns: repeat(auto-fit, minmax(260px, 1fr));
    gap: 12px;
  }
  .panel {
    background: var(--ew-surface);
    border: 1px solid var(--ew-border);
    border-radius: 8px;
    padding: 8px;
  }
  .panel-label {
    font-size: 0.78rem;
    font-weight: 600;
    color: var(--ew-muted);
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
    background: var(--ew-bg);
    touch-action: none;
    cursor: crosshair;
  }
  .controls {
    display: grid;
    grid-template-columns: repeat(auto-fit, minmax(190px, 1fr));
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
    accent-color: var(--ew-accent);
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
    padding: 6px 10px;
    border-radius: 6px;
    border: 1px solid var(--ew-border);
    background: var(--ew-surface);
    color: var(--ew-fg);
    cursor: pointer;
  }
  button:hover {
    border-color: var(--ew-accent);
  }
  button:focus-visible,
  input[type="range"]:focus-visible,
  canvas:focus-visible {
    outline: 2px solid var(--ew-accent);
    outline-offset: 2px;
  }
  .readout {
    margin-top: 10px;
    padding: 7px 10px;
    border-radius: 6px;
    background: var(--ew-surface);
    border: 1px solid var(--ew-border);
    font-size: 0.8rem;
    font-variant-numeric: tabular-nums;
    display: flex;
    flex-wrap: wrap;
    gap: 8px 16px;
    color: var(--ew-muted);
  }
  .prompt {
    margin-top: 10px;
    padding: 8px 10px;
    border-left: 3px solid var(--ew-accent);
    background: var(--ew-surface);
    border-radius: 0 6px 6px 0;
    font-size: 0.82rem;
    line-height: 1.45;
  }
  .hint {
    margin: 8px 0 0;
    font-size: 0.78rem;
    color: var(--ew-muted);
  }
  kbd {
    font: inherit;
    font-weight: 600;
    padding: 0 4px;
    border: 1px solid var(--ew-border);
    border-radius: 4px;
  }
  ${SR_ONLY_CSS}
  @media (prefers-reduced-motion: reduce) {
    * { transition: none !important; animation: none !important; }
  }
`;

const BaseElement: typeof HTMLElement =
  typeof HTMLElement !== "undefined" ? HTMLElement : (class {} as typeof HTMLElement);

function parseVecAttr(val: string | null): Vec2 | null {
  if (!val) return null;
  const parts = val.split(",").map((s) => Number(s.trim()));
  if (parts.length === 2 && parts.every((v) => Number.isFinite(v))) {
    return [wrapToPi(parts[0]), wrapToPi(parts[1])];
  }
  return null;
}

export class EdgeTunnelElement extends BaseElement {
  static observedAttributes = ["data-preset", "data-edge-step", "data-order", "data-q1", "data-q2"];

  private root: ShadowRoot;
  private arm: Planar2LinkArm;
  private qStart: Vec2;
  private qGoal: Vec2;
  private edgeStep: number;
  private order: EdgeCheckOrder = "sequential";
  private grid: CSpaceGrid;
  private gridDirty = true;
  private rafPending = false;
  private rafId: number | null = null;
  private drag: DragMode = { kind: "none" };
  private lastEval!: EdgeEvaluation;
  private activeEnd: "qStart" | "qGoal" = "qStart"; // endpoint the arrow keys move (1 / 2 choose)
  private lastVerdict: string | null = null;
  private announcer!: Announcer;
  private stopTheme: () => void = () => {};

  private csCanvas!: HTMLCanvasElement;
  private wsCanvas!: HTMLCanvasElement;
  private csBufferCanvas: HTMLCanvasElement;
  private csImageData: ImageData | null = null;

  private stepSlider!: HTMLInputElement;
  private radiusSlider!: HTMLInputElement;
  private stepVal!: HTMLElement;
  private radiusVal!: HTMLElement;
  private orderBtn!: HTMLButtonElement;
  private statusBadge!: HTMLElement;
  private readoutEl!: HTMLElement;

  constructor() {
    super();
    this.root = this.attachShadow({ mode: "open" });
    this.arm = new Planar2LinkArm(
      CHAPTER04_EDGE_PRESET.l1,
      CHAPTER04_EDGE_PRESET.l2,
      CHAPTER04_EDGE_PRESET.obstacles,
    );
    this.qStart = [...CHAPTER04_EDGE_PRESET.qStart];
    this.qGoal = [...CHAPTER04_EDGE_PRESET.qGoal];
    this.edgeStep = CHAPTER04_EDGE_PRESET.edgeStep;
    this.grid = this.arm.cspaceGrid(180);
    this.csBufferCanvas = document.createElement("canvas");
    this.csBufferCanvas.width = this.grid.n;
    this.csBufferCanvas.height = this.grid.n;
    this.buildDom();
    this.lastEval = evaluateEdgeTunnelling(this.arm, this.qStart, this.qGoal, this.edgeStep, this.order);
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
    this.scheduleRender(false);
  }

  private applyAttributes(): void {
    const stepAttr = Number(this.getAttribute("data-edge-step"));
    if (Number.isFinite(stepAttr) && stepAttr > 0) {
      this.edgeStep = Math.max(0.02, Math.min(2.0, stepAttr));
    }
    const orderAttr = this.getAttribute("data-order");
    if (orderAttr === "bisection" || orderAttr === "sequential") {
      this.order = orderAttr;
    }
    const q1 = parseVecAttr(this.getAttribute("data-q1"));
    if (q1) this.qStart = q1;
    const q2 = parseVecAttr(this.getAttribute("data-q2"));
    if (q2) this.qGoal = q2;
    this.lastEval = evaluateEdgeTunnelling(this.arm, this.qStart, this.qGoal, this.edgeStep, this.order);
  }

  getState(): {
    edgeStep: number;
    order: EdgeCheckOrder;
    qStart: Vec2;
    qGoal: Vec2;
    radius: number;
    evaluation: EdgeEvaluation;
  } {
    this.lastEval = evaluateEdgeTunnelling(this.arm, this.qStart, this.qGoal, this.edgeStep, this.order);
    return {
      edgeStep: this.edgeStep,
      order: this.order,
      qStart: [this.qStart[0], this.qStart[1]],
      qGoal: [this.qGoal[0], this.qGoal[1]],
      radius: this.arm.obstacles[0].r,
      evaluation: this.lastEval,
    };
  }

  private buildDom(): void {
    this.root.innerHTML = `
      <style>${STYLES}</style>
      <div class="card" role="region" aria-label="Edge Checking and Tunnelling Interactive Explorer">
        <div class="header">
          <span class="title">Edge Resolution vs Thin Wall: Discrete Sampling vs Continuous Sweep</span>
          <span class="badge tunnel" id="status-badge">▲ TUNNELLED</span>
        </div>
        <div class="panels">
          <div class="panel">
            <div class="panel-label">
              <span>C-Space Segment q₁ → q₂</span>
              <span>Drag q₁ or q₂ endpoints</span>
            </div>
            <canvas id="cs-canvas" width="380" height="380" tabindex="0" role="application"
              aria-roledescription="interactive plot" aria-describedby="kbd-help"
              aria-label="C-space: the straight edge from q1 to q2, its collision-check samples and the wall's C-obstacle. Drag q1 or q2."></canvas>
          </div>
          <div class="panel">
            <div class="panel-label">
              <span>Swept Arm Poses in 𝒲 [m]</span>
              <span>Drag thin obstacle</span>
            </div>
            <canvas id="ws-canvas" width="380" height="380" tabindex="0" role="application"
              aria-roledescription="interactive plot" aria-describedby="kbd-help"
              aria-label="Workspace: the arm at each checked sample and along the whole sweep, and the thin wall. Drag the wall."></canvas>
          </div>
        </div>
        <p class="hint" id="kbd-help">Keyboard: in the C-space plot, <kbd>1</kbd> / <kbd>2</kbd> pick q₁ or q₂ and the
          arrows move it; in the workspace plot the arrows move the wall (<kbd>Shift</kbd>: bigger steps).</p>
        <div class="controls">
          <label class="slider-row">
            <span class="slider-top"><span>Edge resolution (edge_step)</span><strong id="step-val"></strong></span>
            <input id="step-slider" type="range" min="0.02" max="2.00" step="0.02" aria-label="Edge check step size in radians">
          </label>
          <label class="slider-row">
            <span class="slider-top"><span>Wall radius</span><strong id="rad-val"></strong></span>
            <input id="rad-slider" type="range" min="0.03" max="0.28" step="0.01" aria-label="Thin wall radius in meters">
          </label>
          <div class="actions">
            <button type="button" id="fine-btn">Fine check (0.05)</button>
            <button type="button" id="coarse-btn">Coarse tunnel (0.50)</button>
            <button type="button" id="order-btn">Order: Sequential</button>
            <button type="button" id="reset-btn">Reset</button>
          </div>
        </div>
        <div class="readout" id="readout"></div>
        <p class="sr" id="announce" aria-live="polite"></p>
        <div class="prompt">
          <strong>Predict, then try:</strong> A straight segment of length 1.90 rad crosses a 0.075 m disk.
          Drag <em>edge_step</em> down from 0.50 rad until the discrete sample markers land inside the orange wall,
          then compare <em>Sequential</em> and <em>Bisection</em> at 0.20 rad and again at 0.05 rad. Before each switch,
          predict which one finds the wall in fewer checks. (Neither always wins: it depends on where the wall sits along the edge.)
        </div>
      </div>
    `;

    this.csCanvas = this.root.getElementById("cs-canvas") as HTMLCanvasElement;
    this.wsCanvas = this.root.getElementById("ws-canvas") as HTMLCanvasElement;
    this.stepSlider = this.root.getElementById("step-slider") as HTMLInputElement;
    this.radiusSlider = this.root.getElementById("rad-slider") as HTMLInputElement;
    this.stepVal = this.root.getElementById("step-val") as HTMLElement;
    this.radiusVal = this.root.getElementById("rad-val") as HTMLElement;
    this.orderBtn = this.root.getElementById("order-btn") as HTMLButtonElement;
    this.statusBadge = this.root.getElementById("status-badge") as HTMLElement;
    this.readoutEl = this.root.getElementById("readout") as HTMLElement;
    this.announcer = new Announcer(this.root.getElementById("announce") as HTMLElement);

    this.bindEvents();
  }

  private bindEvents(): void {
    this.stepSlider.addEventListener("input", () => {
      this.edgeStep = Number(this.stepSlider.value);
      this.scheduleRender(false);
    });
    this.radiusSlider.addEventListener("input", () => {
      this.arm.obstacles[0].r = Number(this.radiusSlider.value);
      this.scheduleRender(true);
    });
    this.root.getElementById("fine-btn")!.addEventListener("click", () => {
      this.edgeStep = 0.05;
      this.scheduleRender(false);
    });
    this.root.getElementById("coarse-btn")!.addEventListener("click", () => {
      this.edgeStep = 0.5;
      this.scheduleRender(false);
    });
    this.orderBtn.addEventListener("click", () => {
      this.order = this.order === "sequential" ? "bisection" : "sequential";
      this.scheduleRender(false);
    });
    this.root.getElementById("reset-btn")!.addEventListener("click", () => {
      this.arm.obstacles = CHAPTER04_EDGE_PRESET.obstacles.map((o) => ({ ...o }));
      this.qStart = [...CHAPTER04_EDGE_PRESET.qStart];
      this.qGoal = [...CHAPTER04_EDGE_PRESET.qGoal];
      this.edgeStep = CHAPTER04_EDGE_PRESET.edgeStep;
      this.order = "sequential";
      this.scheduleRender(true);
    });

    // Drag qStart / qGoal on C-space canvas
    this.csCanvas.addEventListener("pointerdown", (e) => {
      const [t1, t2] = this.canvasToCspace(e);
      const d1 = Math.hypot(t1 - this.qStart[0], t2 - this.qStart[1]);
      const d2 = Math.hypot(t1 - this.qGoal[0], t2 - this.qGoal[1]);
      this.drag = d1 <= d2 ? { kind: "qStart" } : { kind: "qGoal" };
      this.csCanvas.setPointerCapture(e.pointerId);
      this.updateDraggedEndpoint(t1, t2);
    });
    this.csCanvas.addEventListener("pointermove", (e) => {
      if (this.drag.kind !== "qStart" && this.drag.kind !== "qGoal") return;
      const [t1, t2] = this.canvasToCspace(e);
      this.updateDraggedEndpoint(t1, t2);
    });
    const endCs = () => {
      this.drag = { kind: "none" };
    };
    this.csCanvas.addEventListener("pointerup", endCs);
    this.csCanvas.addEventListener("pointercancel", endCs);

    // Drag thin wall obstacle on Workspace canvas
    this.wsCanvas.addEventListener("pointerdown", (e) => {
      const [wx, wy] = this.canvasToWorld(e);
      const obs = this.arm.obstacles[0];
      if (Math.hypot(wx - obs.cx, wy - obs.cy) <= obs.r + 0.14) {
        this.drag = { kind: "obstacle", offsetX: obs.cx - wx, offsetY: obs.cy - wy };
        this.wsCanvas.setPointerCapture(e.pointerId);
      }
    });
    this.wsCanvas.addEventListener("pointermove", (e) => {
      if (this.drag.kind !== "obstacle") return;
      const [wx, wy] = this.canvasToWorld(e);
      const obs = this.arm.obstacles[0];
      obs.cx = Math.max(-1.85, Math.min(1.85, wx + this.drag.offsetX));
      obs.cy = Math.max(-1.85, Math.min(1.85, wy + this.drag.offsetY));
      this.scheduleRender(true);
    });
    const endWs = () => {
      this.drag = { kind: "none" };
    };
    this.wsCanvas.addEventListener("pointerup", endWs);
    this.wsCanvas.addEventListener("pointercancel", endWs);

    // Keyboard: everything the pointer can do. C-space: 1 / 2 pick the endpoint, arrows move it (θ₁ left/right,
    // θ₂ up/down). Workspace: arrows move the wall. Shift takes bigger steps.
    const ARROWS: Record<string, Vec2> = { ArrowLeft: [-1, 0], ArrowRight: [1, 0], ArrowDown: [0, -1], ArrowUp: [0, 1] };
    this.csCanvas.addEventListener("keydown", (e) => {
      if (e.key === "1" || e.key === "2") {
        this.activeEnd = e.key === "1" ? "qStart" : "qGoal";
        this.announcer.sayNow(`${e.key === "1" ? "q1" : "q2"} selected. Arrow keys move it.`);
      } else if (e.key in ARROWS) {
        const [dx, dy] = ARROWS[e.key];
        const step = e.shiftKey ? 0.15 : 0.05; // radians
        const q = this[this.activeEnd];
        this.drag = { kind: this.activeEnd };
        this.updateDraggedEndpoint(q[0] + dx * step, q[1] + dy * step);
        this.drag = { kind: "none" };
      } else {
        return;
      }
      e.preventDefault();
      this.scheduleRender(false);
    });
    this.wsCanvas.addEventListener("keydown", (e) => {
      if (!(e.key in ARROWS)) return;
      const [dx, dy] = ARROWS[e.key];
      const step = e.shiftKey ? 0.15 : 0.05; // metres
      const obs = this.arm.obstacles[0];
      obs.cx = Math.max(-1.85, Math.min(1.85, obs.cx + dx * step));
      obs.cy = Math.max(-1.85, Math.min(1.85, obs.cy + dy * step));
      e.preventDefault();
      this.scheduleRender(true);
    });
    // The active-endpoint ring is drawn only while the C-space plot has keyboard focus.
    this.csCanvas.addEventListener("focus", () => this.scheduleRender(false));
    this.csCanvas.addEventListener("blur", () => this.scheduleRender(false));
  }

  private updateDraggedEndpoint(t1: number, t2: number): void {
    const clamped: Vec2 = [Math.max(-Math.PI, Math.min(Math.PI, t1)), Math.max(-Math.PI, Math.min(Math.PI, t2))];
    if (this.drag.kind === "qStart") this.qStart = clamped;
    else if (this.drag.kind === "qGoal") this.qGoal = clamped;
    this.scheduleRender(false);
  }

  private canvasToCspace(e: PointerEvent): Vec2 {
    const rect = this.csCanvas.getBoundingClientRect();
    const nx = (e.clientX - rect.left) / rect.width;
    const ny = (e.clientY - rect.top) / rect.height;
    return [-Math.PI + nx * 2 * Math.PI, Math.PI - ny * 2 * Math.PI];
  }

  private canvasToWorld(e: PointerEvent): Vec2 {
    const rect = this.wsCanvas.getBoundingClientRect();
    const nx = (e.clientX - rect.left) / rect.width;
    const ny = (e.clientY - rect.top) / rect.height;
    const lim = 2.0;
    return [-lim + nx * 2 * lim, lim - ny * 2 * lim];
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
      bg: get("--ew-bg", "#ffffff"),
      fg: get("--ew-fg", "#1e293b"),
      muted: get("--ew-muted", "#475569"),
      grid: get("--ew-grid", "rgba(100,116,139,0.18)"),
      safe: get("--ew-safe", "#0072b2"),
      hit: get("--ew-hit", "#d55e00"),
      ok: get("--ew-ok", "#009e73"),
    };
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
      const srcRow = n - 1 - r;
      for (let c = 0; c < n; c++) {
        const hit = occ[srcRow * n + c] === 1;
        const idx = (r * n + c) * 4;
        if (hit) {
          data[idx] = 213;
          data[idx + 1] = 94;
          data[idx + 2] = 0;
          data[idx + 3] = 120;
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

  private render(): void {
    if (this.gridDirty) {
      this.grid = this.arm.cspaceGrid(180);
      this.gridDirty = false;
      this.paintCSpaceBitmap();
    }

    this.lastEval = evaluateEdgeTunnelling(this.arm, this.qStart, this.qGoal, this.edgeStep, this.order);
    const ev = this.lastEval;
    const palette = this.getThemeColors();

    this.drawCSpace(palette, ev);
    this.drawWorkspace(palette, ev);

    this.stepSlider.value = this.edgeStep.toFixed(2);
    this.radiusSlider.value = this.arm.obstacles[0].r.toFixed(2);
    this.stepVal.textContent = `${this.edgeStep.toFixed(2)} rad (${ev.totalSamples} pts)`;
    this.radiusVal.textContent = `${this.arm.obstacles[0].r.toFixed(2)} m`;
    this.orderBtn.textContent = `Order: ${this.order === "sequential" ? "Sequential" : "Bisection"}`;

    if (ev.tunnelled) {
      this.statusBadge.textContent = "▲ TUNNELLED (FALSE VALID)";
      this.statusBadge.className = "badge tunnel";
    } else if (!ev.discreteValid) {
      this.statusBadge.textContent = "✓ BLOCKED CAUGHT";
      this.statusBadge.className = "badge caught";
    } else {
      this.statusBadge.textContent = "● ACTUALLY CLEAR";
      this.statusBadge.className = "badge clear";
    }

    // Screen readers hear the verdict when it changes (once the motion settles), not every frame of a drag.
    const verdict = ev.tunnelled
      ? `Tunnelled: the discrete check says valid, but the arm passes through the wall. ${ev.totalSamples} samples.`
      : !ev.discreteValid
        ? `Caught: the discrete check finds the wall after ${ev.checksUsed} of ${ev.totalSamples} checks.`
        : "Clear: the edge really misses the wall.";
    const verdictKind = ev.tunnelled ? "tunnel" : !ev.discreteValid ? "caught" : "clear";
    if (this.lastVerdict === null) this.announcer.prime(verdict);
    else if (verdictKind !== this.lastVerdict) this.announcer.say(verdict);
    this.lastVerdict = verdictKind;

    const missedCount = ev.tunnelled ? ev.continuousHits : 0;
    this.readoutEl.innerHTML =
      `<span><strong>Discrete:</strong> ${ev.discreteValid ? "valid" : "blocked"}</span>` +
      `<span><strong>Continuous ref:</strong> ${ev.continuousValid ? "clear" : "COLLIDING"}</span>` +
      `<span><strong>Checks to verdict:</strong> ${ev.checksUsed} / ${ev.totalSamples}</span>` +
      `<span><strong>Swept wall hits missed:</strong> ${missedCount}</span>` +
      `<span><strong>Min clearance:</strong> ${ev.minClearance >= 0 ? "+" : ""}${ev.minClearance.toFixed(3)} m</span>`;
  }

  private drawCSpace(
    palette: ReturnType<EdgeTunnelElement["getThemeColors"]>,
    ev: EdgeEvaluation,
  ): void {
    const ctx = this.csCanvas.getContext("2d");
    if (!ctx) return;
    const W = this.csCanvas.width;
    const H = this.csCanvas.height;
    const toPx = (q: Vec2): Vec2 => [
      ((q[0] + Math.PI) / (2 * Math.PI)) * W,
      ((Math.PI - q[1]) / (2 * Math.PI)) * H,
    ];

    ctx.clearRect(0, 0, W, H);
    ctx.fillStyle = palette.bg;
    ctx.fillRect(0, 0, W, H);
    ctx.drawImage(this.csBufferCanvas, 0, 0, W, H);

    // Axis zero lines
    ctx.strokeStyle = palette.grid;
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(W / 2, 0);
    ctx.lineTo(W / 2, H);
    ctx.moveTo(0, H / 2);
    ctx.lineTo(W, H / 2);
    ctx.stroke();

    // Draw continuous reference path segment colored per fine validity
    const cPts = ev.continuousSamples;
    for (let i = 0; i < cPts.length - 1; i++) {
      const pA = toPx(cPts[i].q);
      const pB = toPx(cPts[i + 1].q);
      ctx.strokeStyle = cPts[i].valid && cPts[i + 1].valid ? palette.safe : palette.hit;
      ctx.lineWidth = cPts[i].valid && cPts[i + 1].valid ? 2.5 : 5.5;
      ctx.beginPath();
      ctx.moveTo(pA[0], pA[1]);
      ctx.lineTo(pB[0], pB[1]);
      ctx.stroke();
    }

    // Discrete sample points
    for (const s of ev.discreteSamples) {
      const [px, py] = toPx(s.q);
      if (!s.valid) {
        ctx.strokeStyle = palette.hit;
        ctx.lineWidth = 2.5;
        ctx.beginPath();
        ctx.moveTo(px - 5, py - 5);
        ctx.lineTo(px + 5, py + 5);
        ctx.moveTo(px + 5, py - 5);
        ctx.lineTo(px - 5, py + 5);
        ctx.stroke();
      } else {
        ctx.beginPath();
        ctx.arc(px, py, s.checked ? 4.5 : 3.2, 0, 2 * Math.PI);
        ctx.fillStyle = s.checked ? palette.safe : palette.muted;
        ctx.fill();
        ctx.strokeStyle = palette.bg;
        ctx.lineWidth = 1.2;
        ctx.stroke();
      }
    }

    // Endpoint labels q1, q2
    ctx.fillStyle = palette.fg;
    ctx.font = "700 11px system-ui, sans-serif";
    const [x1, y1] = toPx(this.qStart);
    const [x2, y2] = toPx(this.qGoal);
    ctx.fillText("q₁", x1 + 8, y1 + 4);
    ctx.fillText("q₂", x2 + 8, y2 + 4);

    // Keyboard: ring the endpoint the arrow keys move, while this plot has focus.
    if (this.root.activeElement === this.csCanvas) {
      const [ax, ay] = this.activeEnd === "qStart" ? [x1, y1] : [x2, y2];
      ctx.save();
      ctx.setLineDash([4, 3]);
      ctx.lineWidth = 2;
      ctx.strokeStyle = palette.fg;
      ctx.beginPath();
      ctx.arc(ax, ay, 11, 0, 2 * Math.PI);
      ctx.stroke();
      ctx.restore();
    }
  }

  private drawWorkspace(
    palette: ReturnType<EdgeTunnelElement["getThemeColors"]>,
    ev: EdgeEvaluation,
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

    // Light grid
    ctx.strokeStyle = palette.grid;
    ctx.lineWidth = 1;
    for (let g = -1.5; g <= 1.5; g += 0.5) {
      const [px, py] = toPx(g, g);
      ctx.beginPath();
      ctx.moveTo(px, 0);
      ctx.lineTo(px, H);
      ctx.moveTo(0, py);
      ctx.lineTo(W, py);
      ctx.stroke();
    }

    const [ox, oy] = toPx(0, 0);

    // Swept continuous ghosts showing colliding zone vs safe zone
    const stride = Math.max(1, Math.floor(ev.continuousSamples.length / 40));
    for (let i = 0; i < ev.continuousSamples.length; i += stride) {
      const s = ev.continuousSamples[i];
      const pose = this.arm.fk(s.q);
      const [ex, ey] = toPx(pose.elbow[0], pose.elbow[1]);
      const [gx, gy] = toPx(pose.ee[0], pose.ee[1]);
      ctx.strokeStyle = s.valid ? "rgba(0, 114, 178, 0.14)" : "rgba(213, 94, 0, 0.55)";
      ctx.lineWidth = s.valid ? 2 : 3.5;
      ctx.beginPath();
      ctx.moveTo(ox, oy);
      ctx.lineTo(ex, ey);
      ctx.lineTo(gx, gy);
      ctx.stroke();
    }

    // Thin obstacle circle
    for (const obs of this.arm.obstacles) {
      const [cx, cy] = toPx(obs.cx, obs.cy);
      ctx.beginPath();
      ctx.arc(cx, cy, scaleR(obs.r), 0, 2 * Math.PI);
      ctx.fillStyle = "rgba(213, 94, 0, 0.30)";
      ctx.fill();
      ctx.lineWidth = 2;
      ctx.strokeStyle = palette.hit;
      ctx.stroke();
    }

    // Discrete tested arm configurations (straddling obstacle when coarse!)
    for (const s of ev.discreteSamples) {
      const pose = this.arm.fk(s.q);
      const [ex, ey] = toPx(pose.elbow[0], pose.elbow[1]);
      const [gx, gy] = toPx(pose.ee[0], pose.ee[1]);
      ctx.strokeStyle = s.valid ? palette.fg : palette.hit;
      ctx.lineWidth = 2.6;
      ctx.beginPath();
      ctx.moveTo(ox, oy);
      ctx.lineTo(ex, ey);
      ctx.lineTo(gx, gy);
      ctx.stroke();

      ctx.beginPath();
      ctx.arc(gx, gy, 3.5, 0, 2 * Math.PI);
      ctx.fillStyle = s.valid ? palette.safe : palette.hit;
      ctx.fill();
    }

    ctx.fillStyle = palette.fg;
    ctx.fillRect(ox - 5, oy - 5, 10, 10);
  }
}

export function registerEdgeTunnel(): void {
  if (typeof customElements !== "undefined" && !customElements.get("edge-tunnel")) {
    customElements.define("edge-tunnel", EdgeTunnelElement);
  }
}
