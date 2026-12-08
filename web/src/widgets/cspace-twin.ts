import { CHAPTER01_PRESET } from "../core/index";
import { CircleObstacle, CSpaceGrid, Planar2LinkArm, Vec2, wrapToPi } from "../core/planar2link";
import {
  armPx, clearCanvas, cObstacleBitmap, cross, crosshair, disk, drawGrid, focusRing, polyline, SquareView, squareView, wrapMarkers,
} from "./canvas-kit";
import { Announcer, sliderRow, ThemeColors, themeColors, WIDGET_CSS } from "./page-theme";
import { arrowNudge, define, Widget } from "./widget";

type DragTarget =
  | { kind: "none" }
  | { kind: "obstacle"; index: number; offsetX: number; offsetY: number }
  | { kind: "elbow" }
  | { kind: "ee" }
  | { kind: "cspace" };

const STYLES = `
  ${WIDGET_CSS}
  :host { --w-cobs: rgba(213, 94, 0, 0.451); }
  :host([data-dark]) { --w-cobs: rgba(251, 146, 60, 0.451); }
  .badge.safe { background: rgba(0, 114, 178, 0.1); }
  button { padding: 6px 11px; }
`;

export class CSpaceTwinElement extends Widget {
  static observedAttributes = ["data-preset", "data-q"];

  private arm: Planar2LinkArm;
  private q: Vec2;
  private grid: CSpaceGrid;
  private gridDirty = true;
  private drag: DragTarget = { kind: "none" };
  private hoveredObs = -1;
  private selectedObs = -1; // obstacle moved by the arrow keys (O selects, Esc releases)
  private keyMoved: "arm" | "obstacle" | null = null; // what the last key press moved, to say once it settles
  private announcer!: Announcer;

  private wsCanvas!: HTMLCanvasElement;
  private csCanvas!: HTMLCanvasElement;
  private csBufferCanvas: HTMLCanvasElement;
  private wsView!: SquareView; // workspace [-2, 2]² m
  private csView!: SquareView; // C-space [-π, π]²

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
    this.arm = new Planar2LinkArm(
      CHAPTER01_PRESET.l1,
      CHAPTER01_PRESET.l2,
      CHAPTER01_PRESET.obstacles,
    );
    this.q = [...CHAPTER01_PRESET.q];
    this.grid = this.arm.cspaceGrid(180);
    this.csBufferCanvas = document.createElement("canvas");
    this.buildDom();
  }

  protected refresh(): void {
    this.applyAttributes();
    this.scheduleRender(true);
  }

  protected themeChanged(): void {
    this.scheduleRender(true); // the C-obstacle colour changes too
  }

  protected stop(): void {
    this.announcer.cancel();
  }

  private applyAttributes(): void {
    const q = this.vecAttr("data-q");
    if (q) this.q = [wrapToPi(q[0]), wrapToPi(q[1])];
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
          ${sliderRow("t1", "θ₁ (shoulder)", "Shoulder angle theta 1 in radians", "-3.1416", "3.1416", "0.01")}
          ${sliderRow("t2", "θ₂ (elbow)", "Elbow angle theta 2 in radians", "-3.1416", "3.1416", "0.01")}
          ${sliderRow("r1", "Obstacle 1 radius", "Obstacle 1 radius in meters", "0.05", "0.50", "0.01")}
          <div class="actions">
            <button type="button" id="flip-btn" title="Switch to the opposite elbow-up/elbow-down IK solution">Flip elbow</button>
            <button type="button" id="hit-btn" title="Jump to a configuration where the forearm hits Obstacle 1">Test hit</button>
            <button type="button" id="reset-btn">Reset</button>
          </div>
        </div>
        <div class="readout" id="readout"></div>
        <p class="sr" id="announce" aria-live="polite"></p>
        <div class="prompt">
          <strong>Predict, then try:</strong> Drag <em>Obstacle 1</em> (or press <kbd>O</kbd> in the workspace plot and use
          the arrow keys) straight toward the square shoulder base at (0, 0). Predict whether all θ₁ values or all θ₂
          values vanish first, then watch the orange C-obstacle sweep across the right plot, or listen to how much of
          C-space it blocks.
        </div>
      </div>
    `;

    this.wsCanvas = this.root.getElementById("ws-canvas") as HTMLCanvasElement;
    this.csCanvas = this.root.getElementById("cs-canvas") as HTMLCanvasElement;
    this.wsView = squareView(this.wsCanvas, 2.0);
    this.csView = squareView(this.csCanvas, Math.PI);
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
      const [wx, wy] = this.wsView.fromEvent(e);
      // Priority 1: grab an obstacle
      const i = this.obstacleAt(wx, wy);
      if (i >= 0) {
        const obs = this.arm.obstacles[i];
        this.drag = { kind: "obstacle", index: i, offsetX: obs.cx - wx, offsetY: obs.cy - wy };
        this.wsCanvas.setPointerCapture(e.pointerId);
        return;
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
      const [wx, wy] = this.wsView.fromEvent(e);
      if (this.drag.kind === "none") {
        const hit = this.obstacleAt(wx, wy);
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
      const [t1, t2] = this.csView.fromEvent(e);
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
    const onKey = (e: KeyboardEvent, inWorkspace: boolean) => {
      const n = this.arm.obstacles.length;
      const nudge = arrowNudge(e); // metres for an obstacle, radians for the arm
      if (inWorkspace && (e.key === "o" || e.key === "O")) {
        this.selectedObs = this.selectedObs + 1 < n ? this.selectedObs + 1 : -1;
        this.announcer.sayNow(this.selectedObs >= 0
          ? `${this.obstacleName(this.selectedObs)} selected. Arrow keys move it, Escape lets go.`
          : "No obstacle selected. Arrow keys move the arm.");
      } else if (inWorkspace && e.key === "Escape" && this.selectedObs >= 0) {
        this.announcer.sayNow(`${this.obstacleName(this.selectedObs)} released. Arrow keys move the arm.`);
        this.selectedObs = -1;
      } else if (nudge) {
        const [dx, dy] = nudge;
        if (inWorkspace && this.selectedObs >= 0) {
          const obs = this.arm.obstacles[this.selectedObs];
          obs.cx = Math.max(-1.85, Math.min(1.85, obs.cx + dx));
          obs.cy = Math.max(-1.85, Math.min(1.85, obs.cy + dy));
          this.keyMoved = "obstacle"; // said in render(), once the C-space grid is recomputed
          this.scheduleRender(true);
        } else {
          this.q = [wrapToPi(this.q[0] + dx), wrapToPi(this.q[1] + dy)];
          this.keyMoved = "arm";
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

  /** Index of the obstacle under (x, y) metres, with a little slack for fingers; -1 for none. */
  private obstacleAt(x: number, y: number): number {
    return this.arm.obstacles.findIndex((o) => Math.hypot(x - o.cx, y - o.cy) <= o.r + 0.08);
  }

  private obstacleName(i: number): string {
    return this.arm.obstacles[i]?.label ?? `Obstacle ${i + 1}`;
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

    const inHit = this.arm.inCollision(this.q);
    const clearance = this.arm.minClearance(this.q);
    const { elbow, ee } = this.arm.fk(this.q);

    this.drawWorkspace(palette, inHit, elbow, ee);
    this.drawCSpace(palette, inHit);

    // Sync sliders & accessible live readout
    this.theta1Slider.value = this.q[0].toFixed(4);
    this.theta2Slider.value = this.q[1].toFixed(4);
    this.radiusSlider.value = this.arm.obstacles[0].r.toFixed(2);
    this.theta1Val.textContent = `${this.q[0].toFixed(2)} rad`;
    this.theta2Val.textContent = `${this.q[1].toFixed(2)} rad`;
    this.radiusVal.textContent = `${this.arm.obstacles[0].r.toFixed(2)} m`;
    // a screen reader speaks the value with its unit, not a bare number
    this.theta1Slider.setAttribute("aria-valuetext", `shoulder angle ${this.q[0].toFixed(2)} radians`);
    this.theta2Slider.setAttribute("aria-valuetext", `elbow angle ${this.q[1].toFixed(2)} radians`);
    this.radiusSlider.setAttribute("aria-valuetext", `obstacle radius ${this.arm.obstacles[0].r.toFixed(2)} metres`);

    this.statusBadge.textContent = inHit ? "✕ IN C-OBS (COLLISION)" : "● IN C-FREE";

    // Screen readers hear the verdict when it changes (once the motion settles), not every frame of a drag.
    const verdict = inHit
      ? "Collision: the arm is inside a C-obstacle."
      : `Free: clearance ${clearance.toFixed(2)} metres.`;
    this.announcer.sayOnChange(String(inHit), verdict);
    // A key press on a plot says what it did, after things settle (#160); the verdict above alone is silent while
    // it doesn't change. Moving an obstacle also says what its C-obstacle now blocks, the prompt's question.
    if (this.keyMoved === "arm") {
      this.announcer.say(`Shoulder ${this.q[0].toFixed(2)} rad, elbow ${this.q[1].toFixed(2)} rad. ${verdict}`);
    } else if (this.keyMoved === "obstacle" && this.selectedObs >= 0) {
      const obs = this.arm.obstacles[this.selectedObs];
      this.announcer.say(`${this.obstacleName(this.selectedObs)} at (${obs.cx.toFixed(2)}, ${obs.cy.toFixed(2)}) m. ` +
        describeCObstacles(this.grid));
    }
    this.keyMoved = null;
    this.statusBadge.className = `badge ${inHit ? "hit" : "safe"}`;

    this.readoutEl.innerHTML =
      `<span><strong>q</strong> = (${this.q[0].toFixed(2)}, ${this.q[1].toFixed(2)}) rad</span>` +
      `<span><strong>EE</strong> = (${ee[0].toFixed(2)}, ${ee[1].toFixed(2)}) m</span>` +
      `<span><strong>Clearance</strong> = ${clearance >= 0 ? "+" : ""}${clearance.toFixed(3)} m</span>` +
      `<span><strong>Obs 1</strong> = (${this.arm.obstacles[0].cx.toFixed(2)}, ${this.arm.obstacles[0].cy.toFixed(2)})</span>`;
  }

  private drawWorkspace(
    palette: ThemeColors,
    inHit: boolean,
    elbow: Vec2,
    ee: Vec2,
  ): void {
    const ctx = this.wsCanvas.getContext("2d");
    if (!ctx) return;
    const { toPx, scale } = this.wsView;
    clearCanvas(ctx, palette.bg);
    // Grid: two strokes per tick, not drawGrid's one path (a lone segment antialiases a little differently).
    const { width: W, height: H } = this.wsCanvas;
    ctx.strokeStyle = palette.grid;
    ctx.lineWidth = 1;
    for (const [x, y] of [-1.5, -1, -0.5, 0, 0.5, 1, 1.5].map((g) => toPx(g, g))) {
      polyline(ctx, [[x, 0], [x, H]]);
      polyline(ctx, [[0, y], [W, y]]);
    }

    // Reach rings
    const [ox, oy] = toPx(0, 0);
    ctx.save();
    ctx.setLineDash([5, 5]);
    ctx.strokeStyle = palette.muted;
    ctx.globalAlpha = 0.5;
    for (const r of [this.arm.l1 + this.arm.l2, Math.abs(this.arm.l1 - this.arm.l2)]) {
      ctx.beginPath();
      ctx.arc(ox, oy, scale(r), 0, 2 * Math.PI);
      ctx.stroke();
    }
    ctx.restore();

    // Obstacles
    this.arm.obstacles.forEach((obs, i) => {
      const [cx, cy] = toPx(obs.cx, obs.cy);
      const pr = scale(obs.r);
      const width = this.hoveredObs === i || this.selectedObs === i ? 3 : 1.8;
      disk(ctx, cx, cy, pr, "rgba(213, 94, 0, 0.28)", palette.hit, width);
      // Keyboard selection ring, so sighted keyboard users see which obstacle the arrows move.
      if (this.selectedObs === i) focusRing(ctx, cx, cy, pr + 6, palette.fg);

      ctx.fillStyle = palette.fg;
      ctx.font = "600 11px system-ui, sans-serif";
      ctx.textAlign = "center";
      ctx.fillText(obs.label ?? `Obs ${i + 1}`, cx, cy + 4);
    });

    // Arm segments
    const [, elbowPx, eePx] = armPx(this.wsView, { base: [0, 0], elbow, ee });
    const armCol = inHit ? palette.hit : palette.safe;
    ctx.lineCap = "round";
    ctx.lineJoin = "round";
    ctx.strokeStyle = armCol;
    ctx.lineWidth = 7;
    polyline(ctx, [[ox, oy], elbowPx, eePx]);

    // Base square, elbow & EE handles
    ctx.fillStyle = palette.fg;
    ctx.fillRect(ox - 6, oy - 6, 12, 12);
    disk(ctx, ...elbowPx, 6, palette.bg, armCol, 3);
    disk(ctx, ...eePx, 7, palette.bg, armCol, 3);
  }

  private drawCSpace(
    palette: ThemeColors,
    inHit: boolean,
  ): void {
    const ctx = this.csCanvas.getContext("2d");
    if (!ctx) return;
    const { width: W, height: H } = this.csCanvas;
    clearCanvas(ctx, palette.bg);
    ctx.drawImage(this.csBufferCanvas, 0, 0, W, H); // live C-obstacle bitmap
    wrapMarkers(ctx, this.csView, this.grid, palette.cobs);
    drawGrid(ctx, this.csView, [0], palette.grid); // zero crosshairs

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
    const [px, py] = this.csView.toPx(...this.q);
    ctx.strokeStyle = palette.grid;
    ctx.setLineDash([4, 4]);
    crosshair(ctx, this.csView, ...this.q);
    ctx.setLineDash([]);

    if (inHit) {
      ctx.strokeStyle = palette.hit;
      ctx.lineWidth = 3;
      cross(ctx, px, py, 7);
    } else {
      disk(ctx, px, py, 7, palette.safe, palette.bg);
    }
  }
}

export const registerCSpaceTwin = define("cspace-twin", CSpaceTwinElement);

/**
 * The C-obstacles in words, from the grid the right plot draws: how much of C-space they cover, and the shoulder
 * angles (columns) and elbow angles (rows) where no pose is free. Those two answer the Predict question without the
 * picture (#160).
 */
export function describeCObstacles(grid: CSpaceGrid): string {
  const { n, occupied } = grid;
  let total = 0;
  let fullColumns = 0;
  let fullRows = 0;
  const columnCount = new Uint32Array(n);
  for (let r = 0; r < n; r++) {
    let rowCount = 0;
    for (let c = 0; c < n; c++) {
      if (occupied[r * n + c]) {
        rowCount++;
        columnCount[c]++;
      }
    }
    total += rowCount;
    if (rowCount === n) fullRows++;
  }
  for (let c = 0; c < n; c++) if (columnCount[c] === n) fullColumns++;
  const pct = (k: number, of: number) => `${Math.round((100 * k) / of)} %`;
  return `C-obstacles cover ${pct(total, n * n)} of C-space. ` +
    `At ${pct(fullColumns, n)} of shoulder angles no elbow angle is free; ` +
    `at ${pct(fullRows, n)} of elbow angles no shoulder angle is free.`;
}
