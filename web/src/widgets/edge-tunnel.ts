import {
  CHAPTER04_EDGE_PRESET,
  EdgeCheckOrder,
  EdgeEvaluation,
  evaluateEdgeTunnelling,
} from "../core/index";
import { CSpaceGrid, Planar2LinkArm, Vec2, wrapToPi } from "../core/planar2link";
import {
  armPx, clearCanvas, cObstacleBitmap, cross, disk, drawGrid, focusRing, polyline, SquareView, squareView, wrapMarkers,
} from "./canvas-kit";
import { Announcer, sliderRow, ThemeColors, themeColors, WIDGET_CSS } from "./page-theme";
import { arrowNudge, define, Widget } from "./widget";

type DragMode =
  | { kind: "none" }
  | { kind: "qStart" }
  | { kind: "qGoal" }
  | { kind: "obstacle"; offsetX: number; offsetY: number };

const STYLES = `
  ${WIDGET_CSS}
  :host { --w-cobs: rgba(213, 94, 0, 0.4706); }
  :host([data-dark]) { --w-cobs: rgba(251, 146, 60, 0.4706); }
  .badge.hit { background: rgba(213, 94, 0, 0.15); }
  .controls { grid-template-columns: repeat(auto-fit, minmax(190px, 1fr)); }
`;

export class EdgeTunnelElement extends Widget {
  static observedAttributes = ["data-preset", "data-edge-step", "data-order", "data-q1", "data-q2"];

  private arm: Planar2LinkArm;
  private qStart: Vec2;
  private qGoal: Vec2;
  private edgeStep: number;
  private order: EdgeCheckOrder = "sequential";
  private grid: CSpaceGrid;
  private gridDirty = true;
  private drag: DragMode = { kind: "none" };
  private lastEval!: EdgeEvaluation;
  private activeEnd: "qStart" | "qGoal" = "qStart"; // endpoint the arrow keys move (1 / 2 choose)
  private announcer!: Announcer;

  private csCanvas!: HTMLCanvasElement;
  private wsCanvas!: HTMLCanvasElement;
  private csBufferCanvas: HTMLCanvasElement;
  private csView!: SquareView; // C-space [-π, π]²
  private wsView!: SquareView; // workspace [-2, 2]² m

  private stepSlider!: HTMLInputElement;
  private radiusSlider!: HTMLInputElement;
  private stepVal!: HTMLElement;
  private radiusVal!: HTMLElement;
  private orderBtn!: HTMLButtonElement;
  private statusBadge!: HTMLElement;
  private readoutEl!: HTMLElement;

  constructor() {
    super();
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
    this.buildDom();
    this.lastEval = evaluateEdgeTunnelling(this.arm, this.qStart, this.qGoal, this.edgeStep, this.order);
  }

  protected refresh(): void {
    this.applyAttributes();
    this.scheduleRender(false);
  }

  protected themeChanged(): void {
    this.scheduleRender(true); // the C-obstacle colour changes too
  }

  protected stop(): void {
    this.announcer.cancel();
  }

  private applyAttributes(): void {
    const stepAttr = this.numAttr("data-edge-step");
    if (stepAttr !== null && stepAttr > 0) this.edgeStep = Math.max(0.02, Math.min(2.0, stepAttr));
    const orderAttr = this.getAttribute("data-order");
    if (orderAttr === "bisection" || orderAttr === "sequential") {
      this.order = orderAttr;
    }
    const q1 = this.vecAttr("data-q1");
    if (q1) this.qStart = [wrapToPi(q1[0]), wrapToPi(q1[1])];
    const q2 = this.vecAttr("data-q2");
    if (q2) this.qGoal = [wrapToPi(q2[0]), wrapToPi(q2[1])];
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
          <span class="badge hit" id="status-badge">▲ TUNNELLED</span>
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
          ${sliderRow("step", "Edge resolution (edge_step)", "Edge check step size in radians", "0.02", "2.00", "0.02")}
          ${sliderRow("rad", "Wall radius", "Thin wall radius in meters", "0.03", "0.28", "0.01")}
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
    this.csView = squareView(this.csCanvas, Math.PI);
    this.wsView = squareView(this.wsCanvas, 2.0);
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
      const [t1, t2] = this.csView.fromEvent(e);
      const d1 = Math.hypot(t1 - this.qStart[0], t2 - this.qStart[1]);
      const d2 = Math.hypot(t1 - this.qGoal[0], t2 - this.qGoal[1]);
      this.drag = d1 <= d2 ? { kind: "qStart" } : { kind: "qGoal" };
      this.csCanvas.setPointerCapture(e.pointerId);
      this.updateDraggedEndpoint(t1, t2);
    });
    this.csCanvas.addEventListener("pointermove", (e) => {
      if (this.drag.kind !== "qStart" && this.drag.kind !== "qGoal") return;
      const [t1, t2] = this.csView.fromEvent(e);
      this.updateDraggedEndpoint(t1, t2);
    });
    const endCs = () => {
      this.drag = { kind: "none" };
    };
    this.csCanvas.addEventListener("pointerup", endCs);
    this.csCanvas.addEventListener("pointercancel", endCs);

    // Drag thin wall obstacle on Workspace canvas
    this.wsCanvas.addEventListener("pointerdown", (e) => {
      const [wx, wy] = this.wsView.fromEvent(e);
      const obs = this.arm.obstacles[0];
      if (Math.hypot(wx - obs.cx, wy - obs.cy) <= obs.r + 0.14) {
        this.drag = { kind: "obstacle", offsetX: obs.cx - wx, offsetY: obs.cy - wy };
        this.wsCanvas.setPointerCapture(e.pointerId);
      }
    });
    this.wsCanvas.addEventListener("pointermove", (e) => {
      if (this.drag.kind !== "obstacle") return;
      const [wx, wy] = this.wsView.fromEvent(e);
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
    this.csCanvas.addEventListener("keydown", (e) => {
      const nudge = arrowNudge(e); // radians
      if (e.key === "1" || e.key === "2") {
        this.activeEnd = e.key === "1" ? "qStart" : "qGoal";
        this.announcer.sayNow(`${e.key === "1" ? "q1" : "q2"} selected. Arrow keys move it.`);
      } else if (nudge) {
        const q = this[this.activeEnd];
        this.drag = { kind: this.activeEnd };
        this.updateDraggedEndpoint(q[0] + nudge[0], q[1] + nudge[1]);
        this.drag = { kind: "none" };
      } else {
        return;
      }
      e.preventDefault();
      this.scheduleRender(false);
    });
    this.wsCanvas.addEventListener("keydown", (e) => {
      const nudge = arrowNudge(e); // metres
      if (!nudge) return;
      const obs = this.arm.obstacles[0];
      obs.cx = Math.max(-1.85, Math.min(1.85, obs.cx + nudge[0]));
      obs.cy = Math.max(-1.85, Math.min(1.85, obs.cy + nudge[1]));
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

  private scheduleRender(recomputeGrid: boolean): void {
    if (recomputeGrid) this.gridDirty = true;
    this.requestFrame(() => this.render());
  }

  private render(): void {
    const palette = themeColors(this);
    if (this.gridDirty) {
      this.grid = this.arm.cspaceGrid(180);
      this.gridDirty = false;
      cObstacleBitmap(this.grid, palette.cobs, this.csBufferCanvas);
    }

    this.lastEval = evaluateEdgeTunnelling(this.arm, this.qStart, this.qGoal, this.edgeStep, this.order);
    const ev = this.lastEval;

    this.drawCSpace(palette, ev);
    this.drawWorkspace(palette, ev);

    this.stepSlider.value = this.edgeStep.toFixed(2);
    this.radiusSlider.value = this.arm.obstacles[0].r.toFixed(2);
    this.stepVal.textContent = `${this.edgeStep.toFixed(2)} rad (${ev.totalSamples} pts)`;
    this.radiusVal.textContent = `${this.arm.obstacles[0].r.toFixed(2)} m`;
    // a screen reader speaks the value with its unit, not a bare number
    this.stepSlider.setAttribute("aria-valuetext", `edge step ${this.edgeStep.toFixed(2)} radians, ${ev.totalSamples} points checked`);
    this.radiusSlider.setAttribute("aria-valuetext", `wall radius ${this.arm.obstacles[0].r.toFixed(2)} metres`);
    this.orderBtn.textContent = `Order: ${this.order === "sequential" ? "Sequential" : "Bisection"}`;

    if (ev.tunnelled) {
      this.statusBadge.textContent = "▲ TUNNELLED (FALSE VALID)";
      this.statusBadge.className = "badge hit";
    } else if (!ev.discreteValid) {
      this.statusBadge.textContent = "✓ BLOCKED CAUGHT";
      this.statusBadge.className = "badge safe";
    } else {
      this.statusBadge.textContent = "● ACTUALLY CLEAR";
      this.statusBadge.className = "badge ok";
    }

    // Screen readers hear the verdict when it changes (once the motion settles), not every frame of a drag.
    const verdict = ev.tunnelled
      ? `Tunnelled: the discrete check says valid, but the arm passes through the wall. ${ev.totalSamples} samples.`
      : !ev.discreteValid
        ? `Caught: the discrete check finds the wall after ${ev.checksUsed} of ${ev.totalSamples} checks.`
        : "Clear: the edge really misses the wall.";
    this.announcer.sayOnChange(ev.tunnelled ? "tunnel" : !ev.discreteValid ? "caught" : "clear", verdict);

    const missedCount = ev.tunnelled ? ev.continuousHits : 0;
    this.readoutEl.innerHTML =
      `<span><strong>Discrete:</strong> ${ev.discreteValid ? "valid" : "blocked"}</span>` +
      `<span><strong>Continuous ref:</strong> ${ev.continuousValid ? "clear" : "COLLIDING"}</span>` +
      `<span><strong>Checks to verdict:</strong> ${ev.checksUsed} / ${ev.totalSamples}</span>` +
      `<span><strong>Swept wall hits missed:</strong> ${missedCount}</span>` +
      `<span><strong>Min clearance:</strong> ${ev.minClearance >= 0 ? "+" : ""}${ev.minClearance.toFixed(3)} m</span>`;
  }

  private drawCSpace(
    palette: ThemeColors,
    ev: EdgeEvaluation,
  ): void {
    const ctx = this.csCanvas.getContext("2d");
    if (!ctx) return;
    const toPx = (q: Vec2): Vec2 => this.csView.toPx(...q);
    clearCanvas(ctx, palette.bg);
    ctx.drawImage(this.csBufferCanvas, 0, 0, this.csCanvas.width, this.csCanvas.height);
    wrapMarkers(ctx, this.csView, this.grid, palette.cobs);
    drawGrid(ctx, this.csView, [0], palette.grid); // axis zero lines

    // Draw continuous reference path segment colored per fine validity
    const cPts = ev.continuousSamples;
    for (let i = 0; i < cPts.length - 1; i++) {
      const valid = cPts[i].valid && cPts[i + 1].valid;
      ctx.strokeStyle = valid ? palette.safe : palette.hit;
      ctx.lineWidth = valid ? 2.5 : 5.5;
      polyline(ctx, [toPx(cPts[i].q), toPx(cPts[i + 1].q)]);
    }

    // Discrete sample points
    for (const s of ev.discreteSamples) {
      const [px, py] = toPx(s.q);
      if (!s.valid) {
        ctx.strokeStyle = palette.hit;
        ctx.lineWidth = 2.5;
        cross(ctx, px, py, 5);
      } else {
        disk(ctx, px, py, s.checked ? 4.5 : 3.2, s.checked ? palette.safe : palette.muted, palette.bg, 1.2);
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
      focusRing(ctx, ax, ay, 11, palette.fg);
    }
  }

  private drawWorkspace(
    palette: ThemeColors,
    ev: EdgeEvaluation,
  ): void {
    const ctx = this.wsCanvas.getContext("2d");
    if (!ctx) return;
    const { toPx, scale } = this.wsView;
    clearCanvas(ctx, palette.bg);
    drawGrid(ctx, this.wsView, [-1.5, -1, -0.5, 0, 0.5, 1, 1.5], palette.grid);

    // Swept continuous ghosts showing colliding zone vs safe zone
    const stride = Math.max(1, Math.floor(ev.continuousSamples.length / 40));
    for (let i = 0; i < ev.continuousSamples.length; i += stride) {
      const s = ev.continuousSamples[i];
      ctx.strokeStyle = s.valid ? "rgba(0, 114, 178, 0.14)" : "rgba(213, 94, 0, 0.55)";
      ctx.lineWidth = s.valid ? 2 : 3.5;
      polyline(ctx, armPx(this.wsView, this.arm.fk(s.q)));
    }

    // Thin obstacle circle
    for (const obs of this.arm.obstacles) {
      disk(ctx, ...toPx(obs.cx, obs.cy), scale(obs.r), "rgba(213, 94, 0, 0.30)", palette.hit);
    }

    // Discrete tested arm configurations (straddling obstacle when coarse!)
    for (const s of ev.discreteSamples) {
      const arm = armPx(this.wsView, this.arm.fk(s.q));
      ctx.strokeStyle = s.valid ? palette.fg : palette.hit;
      ctx.lineWidth = 2.6;
      polyline(ctx, arm);
      disk(ctx, ...arm[2], 3.5, s.valid ? palette.safe : palette.hit);
    }

    const [ox, oy] = toPx(0, 0);
    ctx.fillStyle = palette.fg;
    ctx.fillRect(ox - 5, oy - 5, 10, 10);
  }
}

export const registerEdgeTunnel = define("edge-tunnel", EdgeTunnelElement);
