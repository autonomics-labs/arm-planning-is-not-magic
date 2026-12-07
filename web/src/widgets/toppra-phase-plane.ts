import {
  GeometricPath,
  SCurve,
  ToppSolution,
  arcPath2,
  jointProfiles,
  scurve,
  solveTopp,
  trapezoidDuration,
} from "../core/toppra";
import { followPageScheme } from "./page-theme";

/**
 * <toppra-phase-plane> — chapter 08 widget: TOPP-RA, live.
 *
 * Left: the s–ṡ phase plane of a 2-joint path, with the maximum velocity curve (no faster is possible
 * anywhere), the backward-pass bound (faster and you can't stop in time), and the time-optimal profile.
 * Right: the joint velocities and accelerations that profile produces, against their limits.
 * Bottom: one joint moving 1.2 rad, timed by TOPP (a trapezoid, instant acceleration changes) and by a
 * jerk-limited S-curve (the Ruckig idea), to show what a jerk limit costs.
 *
 * Embed: <toppra-phase-plane data-preset="chapter08" data-v-max="1" data-a-max="2" data-j-max="5">
 *          <img src="figures/08_toppra_phase_profile.png" alt="...">  (fallback, hidden once upgraded)
 *        </toppra-phase-plane>
 */

const PRESETS: Record<string, { vMax: number; aMax: number; jMax: number }> = {
  chapter08: { vMax: 1, aMax: 2, jMax: 5 },
};
const GRID_INTERVALS = 200;
const SCURVE_DISTANCE = 1.2; // rad: joint 1's travel along this path

const STYLES = `
  :host {
    display: block;
    margin: 1.25rem 0;
    font-family: system-ui, -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;
    color: var(--tp-fg, #1e293b);
    --tp-bg: #ffffff;
    --tp-surface: #f8fafc;
    --tp-border: #cbd5e1;
    --tp-muted: #475569;
    --tp-grid: rgba(100, 116, 139, 0.18);
    --tp-mvc: #d55e00;
    --tp-ctrl: #a8508b; /* reddish purple, 4.8:1 on the panel (WCAG 1.4.11); distinct from the vermillion MVC */
    --tp-profile: #0072b2;
    --tp-alt: #009e73;
    --tp-j1: #0072b2;
    --tp-j2: #cc79a7;
  }
  :host([data-dark]) {
    --tp-fg: #e2e8f0;
    --tp-bg: #1e2129;
    --tp-surface: #262a35;
    --tp-border: #3f4756;
    --tp-muted: #94a3b8;
    --tp-grid: rgba(148, 163, 184, 0.22);
    --tp-mvc: #fb923c;
    --tp-ctrl: #e879f9;
    --tp-profile: #38bdf8;
    --tp-alt: #34d399;
    --tp-j1: #38bdf8;
    --tp-j2: #f0abfc;
  }
  .card { background: var(--tp-bg); border: 1px solid var(--tp-border); border-radius: 10px; padding: 14px 16px; }
  .title { font-weight: 700; font-size: 0.98rem; margin-bottom: 10px; }
  .panels { display: grid; grid-template-columns: repeat(auto-fit, minmax(240px, 1fr)); gap: 10px; }
  .panel { background: var(--tp-surface); border: 1px solid var(--tp-border); border-radius: 8px; padding: 6px; }
  .panel-title { margin: 2px 4px 4px; font-size: 0.8rem; font-weight: 600; color: var(--tp-muted); }
  canvas { width: 100%; height: 190px; display: block; }
  .wide { grid-column: 1 / -1; }
  .wide canvas { height: 150px; }
  .controls { display: grid; grid-template-columns: repeat(auto-fit, minmax(170px, 1fr)); gap: 10px 16px; margin-top: 12px; }
  label { display: flex; justify-content: space-between; font-size: 0.85rem; }
  label b { font-variant-numeric: tabular-nums; }
  input[type="range"] { width: 100%; accent-color: var(--tp-profile); }
  input[type="range"]:focus-visible { outline: 2px solid var(--tp-profile); outline-offset: 3px; }
  @media (pointer: coarse) { input[type="range"] { min-height: 32px; } }
  /* Phones: keep the sliders and the readout right under the phase plane they change. Only the visual order
     moves (display: contents + order); the DOM, focus and screen-reader order stay the same. */
  @media (max-width: 640px) {
    .card { display: flex; flex-direction: column; }
    .panels { display: contents; }
    .title { order: 0; }
    .panel.phase { order: 1; }
    .controls { order: 2; }
    .readout { order: 3; }
    .panel { order: 4; margin-top: 10px; }
    .prompt { order: 5; }
  }
  .sr-only { position: absolute; width: 1px; height: 1px; overflow: hidden; clip: rect(0 0 0 0); white-space: nowrap; }
  .readout { margin-top: 10px; padding: 8px 10px; border-radius: 8px; background: var(--tp-surface);
             border: 1px solid var(--tp-border); font-size: 0.86rem; line-height: 1.5; }
  .legend { display: flex; flex-wrap: wrap; gap: 4px 14px; font-size: 0.78rem; color: var(--tp-muted); margin: 0 4px 4px; }
  .key { display: inline-block; width: 18px; height: 3px; vertical-align: middle; margin-right: 4px; }
  .prompt { margin-top: 10px; padding: 8px 10px; border-left: 4px solid var(--tp-profile);
            background: var(--tp-surface); font-size: 0.86rem; }
`;

const BaseElement: typeof HTMLElement =
  typeof HTMLElement !== "undefined" ? HTMLElement : (class {} as typeof HTMLElement);

interface Series {
  xs: number[];
  ys: number[];
  color: string;
  dash?: number[];
  width?: number;
}

export class ToppraPhasePlaneElement extends BaseElement {
  static observedAttributes = ["data-preset", "data-v-max", "data-a-max", "data-j-max"];

  private root: ShadowRoot;
  private path: GeometricPath = arcPath2();
  private vMax = PRESETS.chapter08.vMax;
  private aMax = PRESETS.chapter08.aMax;
  private jMax = PRESETS.chapter08.jMax;
  private solution: ToppSolution | null = null;
  private sCurve: SCurve | null = null;
  private rafPending = false;
  private sliders: Record<"v" | "a" | "j", HTMLInputElement> = {} as never;
  private values: Record<"v" | "a" | "j", HTMLElement> = {} as never;
  private canvases: Record<"phase" | "vel" | "acc" | "jerk", HTMLCanvasElement> = {} as never;
  private readoutEl!: HTMLElement;
  private announceEl!: HTMLElement;
  private announceTimer: ReturnType<typeof setTimeout> | undefined;
  private stopFollowingScheme: (() => void) | null = null;

  constructor() {
    super();
    this.root = this.attachShadow({ mode: "open" });
    this.buildDom();
  }

  connectedCallback(): void {
    // Dark mode in every browser (data-dark on the host); the canvases read CSS colours, so redraw on a flip.
    this.stopFollowingScheme?.();
    this.stopFollowingScheme = followPageScheme(this, () => this.update());
    this.applyAttributes();
    this.update();
  }

  disconnectedCallback(): void {
    this.stopFollowingScheme?.();
    this.stopFollowingScheme = null;
    clearTimeout(this.announceTimer);
  }

  attributeChangedCallback(): void {
    if (!this.isConnected) return;
    this.applyAttributes();
    this.update();
  }

  /** Current limits and results, for tests and debugging. */
  getState(): { vMax: number; aMax: number; jMax: number; duration: number; scurveDuration: number } {
    return {
      vMax: this.vMax,
      aMax: this.aMax,
      jMax: this.jMax,
      duration: this.solution?.duration ?? NaN,
      scurveDuration: this.sCurve?.duration ?? NaN,
    };
  }

  private applyAttributes(): void {
    const preset = PRESETS[this.getAttribute("data-preset") ?? "chapter08"] ?? PRESETS.chapter08;
    const num = (name: string, fallback: number) => {
      const value = Number(this.getAttribute(name));
      return this.hasAttribute(name) && Number.isFinite(value) && value > 0 ? value : fallback;
    };
    this.vMax = num("data-v-max", preset.vMax);
    this.aMax = num("data-a-max", preset.aMax);
    this.jMax = num("data-j-max", preset.jMax);
    this.sliders.v.value = String(this.vMax);
    this.sliders.a.value = String(this.aMax);
    this.sliders.j.value = String(this.jMax);
  }

  private buildDom(): void {
    this.root.innerHTML = `
      <style>${STYLES}</style>
      <div class="card" role="region" aria-label="TOPP-RA phase plane: time-optimal timing of a path under joint limits">
        <div class="title">TOPP-RA, live: the s–ṡ phase plane</div>
        <div class="panels">
          <div class="panel phase">
            <p class="panel-title">Phase plane: path speed ṡ along the path s</p>
            <div class="legend">
              <span><span class="key" style="background:var(--tp-mvc)"></span>max velocity curve</span>
              <span><span class="key" style="background:var(--tp-ctrl)"></span>can still stop</span>
              <span><span class="key" style="background:var(--tp-profile)"></span>time-optimal ṡ</span>
            </div>
            <canvas id="phase" role="img" aria-label="Phase plane: maximum velocity curve, backward-pass bound and the time-optimal path speed"></canvas>
          </div>
          <div class="panel">
            <p class="panel-title">Joint velocities [rad/s] vs time, with ±v_max</p>
            <canvas id="vel" role="img" aria-label="Joint velocities over time with the velocity limit"></canvas>
          </div>
          <div class="panel">
            <p class="panel-title">Joint accelerations [rad/s²] vs time, with ±a_max</p>
            <canvas id="acc" role="img" aria-label="Joint accelerations over time with the acceleration limit"></canvas>
          </div>
          <div class="panel wide">
            <p class="panel-title">One joint moving ${SCURVE_DISTANCE} rad: velocity vs time</p>
            <div class="legend">
              <span><span class="key" style="background:var(--tp-profile)"></span>TOPP (trapezoid, unbounded jerk)</span>
              <span><span class="key" style="background:var(--tp-alt)"></span>jerk-limited S-curve (Ruckig idea)</span>
            </div>
            <canvas id="jerk" role="img" aria-label="Velocity profiles of a trapezoid and a jerk-limited S-curve for the same move"></canvas>
          </div>
        </div>
        <div class="controls">
          ${this.sliderHtml("v", "v_max (both joints)", "rad/s", 0.2, 3, 0.05)}
          ${this.sliderHtml("a", "a_max (both joints)", "rad/s²", 0.2, 6, 0.1)}
          ${this.sliderHtml("j", "j_max (S-curve only)", "rad/s³", 0.5, 50, 0.5)}
        </div>
        <div class="readout" id="readout"></div>
        <div class="sr-only" id="announce" role="status" aria-live="polite"></div>
        <div class="prompt"><b>Predict, then try:</b> double <i>v_max</i> from 1 to 2. Will the path take half the time?
          Then put it back and double <i>a_max</i> instead. Watch where the time-optimal curve touches the vermillion
          maximum velocity curve: in the bend, the acceleration limit (q''·ṡ²) caps the speed, and v_max can't help there.</div>
      </div>`;
    for (const key of ["v", "a", "j"] as const) {
      this.sliders[key] = this.root.getElementById(`${key}-slider`) as HTMLInputElement;
      this.values[key] = this.root.getElementById(`${key}-value`) as HTMLElement;
      this.sliders[key].addEventListener("input", () => {
        const value = Number(this.sliders[key].value);
        if (key === "v") this.vMax = value;
        if (key === "a") this.aMax = value;
        if (key === "j") this.jMax = value;
        this.update();
      });
    }
    for (const id of ["phase", "vel", "acc", "jerk"] as const) {
      this.canvases[id] = this.root.getElementById(id) as HTMLCanvasElement;
    }
    this.readoutEl = this.root.getElementById("readout") as HTMLElement;
    this.announceEl = this.root.getElementById("announce") as HTMLElement;
  }

  private sliderHtml(key: string, label: string, unit: string, min: number, max: number, step: number): string {
    return `<div><label for="${key}-slider"><span>${label}</span><b id="${key}-value"></b></label>
      <input id="${key}-slider" type="range" min="${min}" max="${max}" step="${step}" aria-label="${label} in ${unit}"></div>`;
  }

  /** Recompute (cheap: a few milliseconds) and redraw on the next frame. */
  private update(): void {
    const v = [this.vMax, this.vMax];
    const a = [this.aMax, this.aMax];
    this.solution = solveTopp(this.path, GRID_INTERVALS, v, a);
    this.sCurve = scurve(SCURVE_DISTANCE, this.vMax, this.aMax, this.jMax);
    this.values.v.textContent = `${this.vMax.toFixed(2)} rad/s`;
    this.values.a.textContent = `${this.aMax.toFixed(1)} rad/s²`;
    this.values.j.textContent = `${this.jMax.toFixed(1)} rad/s³`;
    this.renderReadout();
    if (this.rafPending || typeof requestAnimationFrame === "undefined") return;
    this.rafPending = true;
    requestAnimationFrame(() => {
      this.rafPending = false;
      this.draw();
    });
  }

  private renderReadout(): void {
    const sol = this.solution!;
    const accelShare = sol.binding.filter((b) => b === "acceleration").length / sol.binding.length;
    const trapezoid = trapezoidDuration(SCURVE_DISTANCE, this.vMax, this.aMax);
    const extra = (this.sCurve!.duration / trapezoid - 1) * 100;
    // Where the backward pass, not the maximum velocity curve, sets the speed: the arm brakes as late as it can.
    const sdCtrl = sol.xControllable.map(Math.sqrt);
    const sdMvc = sol.xMvc.map(Math.sqrt);
    const braking = sol.sd.filter((v, i) =>
      sdCtrl[i] < sdMvc[i] * 0.999 && Math.abs(v - sdCtrl[i]) <= 1e-9 + 1e-3 * sdCtrl[i]).length / sol.sd.length;
    const brakingText = braking > 0
      ? `On ${(braking * 100).toFixed(0)} % of the path the time-optimal ṡ rides the <i>can still stop</i> curve ` +
        `(TOPP-RA's backward pass): the arm brakes as late as it can.<br>`
      : "";
    this.readoutEl.innerHTML =
      `<b>Path duration: ${sol.duration.toFixed(2)} s</b> &nbsp; ` +
      `The maximum velocity curve is set by the acceleration limit on ${(accelShare * 100).toFixed(0)} % of the path ` +
      `and by the velocity limit on the rest.<br>` + brakingText +
      `One joint, ${SCURVE_DISTANCE} rad: trapezoid <b>${trapezoid.toFixed(2)} s</b>, S-curve ` +
      `<b>${this.sCurve!.duration.toFixed(2)} s</b> (+${extra.toFixed(0)} % for bounded jerk).`;
    // Screen readers hear the result once the user stops moving a slider, not on every tick (WCAG 4.1.3).
    clearTimeout(this.announceTimer);
    this.announceTimer = setTimeout(() => {
      this.announceEl.textContent = `Path duration ${sol.duration.toFixed(2)} seconds; S-curve ` +
        `${this.sCurve!.duration.toFixed(2)} seconds versus trapezoid ${trapezoid.toFixed(2)} seconds.`;
    }, 500);
  }

  private draw(): void {
    const sol = this.solution!;
    const css = getComputedStyle(this);
    const color = (name: string) => css.getPropertyValue(name).trim() || "#0072b2";

    const sdMvc = sol.xMvc.map(Math.sqrt);
    const yMax = Math.max(...sol.sd, 0.1) * 1.8;
    // The "can still stop" bound is drawn last: while braking, the profile rides on it, and drawn first it hid there.
    plot(this.canvases.phase, color, [0, 1], [0, yMax], "s", "ṡ", [
      { xs: sol.s, ys: sdMvc.map((y) => Math.min(y, yMax * 2)), color: color("--tp-mvc"), width: 2 },
      { xs: sol.s, ys: sol.sd, color: color("--tp-profile"), width: 2.5 },
      { xs: sol.s, ys: sol.xControllable.map(Math.sqrt), color: color("--tp-ctrl"), dash: [5, 4], width: 2 },
    ]);

    const { qd, qdd } = jointProfiles(this.path, sol);
    const limitLines = (limit: number): Series[] => [
      { xs: [0, sol.duration], ys: [limit, limit], color: color("--tp-muted"), dash: [4, 4], width: 1 },
      { xs: [0, sol.duration], ys: [-limit, -limit], color: color("--tp-muted"), dash: [4, 4], width: 1 },
    ];
    const joint = (rows: number[][], j: number, name: string): Series => ({
      xs: sol.t, ys: rows.map((r) => r[j]), color: color(name), width: 2,
    });
    plot(this.canvases.vel, color, [0, sol.duration], [-this.vMax * 1.25, this.vMax * 1.25], "t [s]", "", [
      ...limitLines(this.vMax), joint(qd, 0, "--tp-j1"), joint(qd, 1, "--tp-j2"),
    ]);
    plot(this.canvases.acc, color, [0, sol.duration], [-this.aMax * 1.3, this.aMax * 1.3], "t [s]", "", [
      ...limitLines(this.aMax), joint(qdd, 0, "--tp-j1"), joint(qdd, 1, "--tp-j2"),
    ]);

    const curve = this.sCurve!;
    const trapezoid = scurve(SCURVE_DISTANCE, this.vMax, this.aMax, 1e9); // infinite jerk = TOPP on a line
    const tEnd = Math.max(curve.duration, trapezoid.duration);
    const times = Array.from({ length: 200 }, (_, i) => (i / 199) * tEnd);
    plot(this.canvases.jerk, color, [0, tEnd], [0, this.vMax * 1.15], "t [s]", "v", [
      { xs: times, ys: times.map((t) => trapezoid.at(t).v), color: color("--tp-profile"), width: 2 },
      { xs: times, ys: times.map((t) => curve.at(t).v), color: color("--tp-alt"), width: 2 },
    ]);
  }
}

/** Minimal line plot with a light grid and axis labels, crisp on high-DPI screens. */
function plot(
  canvas: HTMLCanvasElement,
  color: (name: string) => string,
  xRange: [number, number],
  yRange: [number, number],
  xLabel: string,
  yLabel: string,
  series: Series[],
): void {
  const dpr = typeof window !== "undefined" ? window.devicePixelRatio || 1 : 1;
  const w = canvas.clientWidth || 300;
  const h = canvas.clientHeight || 190;
  canvas.width = Math.round(w * dpr);
  canvas.height = Math.round(h * dpr);
  const ctx = canvas.getContext("2d");
  if (!ctx) return;
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, w, h);
  const pad = { l: 34, r: 8, t: 6, b: 22 };
  const X = (x: number) => pad.l + ((x - xRange[0]) / (xRange[1] - xRange[0])) * (w - pad.l - pad.r);
  const Y = (y: number) => h - pad.b - ((y - yRange[0]) / (yRange[1] - yRange[0])) * (h - pad.t - pad.b);

  ctx.strokeStyle = color("--tp-grid");
  ctx.fillStyle = color("--tp-muted");
  ctx.font = "10px system-ui, sans-serif";
  ctx.lineWidth = 1;
  for (let k = 0; k <= 4; k++) {
    const y = yRange[0] + ((yRange[1] - yRange[0]) * k) / 4;
    ctx.beginPath();
    ctx.moveTo(pad.l, Y(y));
    ctx.lineTo(w - pad.r, Y(y));
    ctx.stroke();
    ctx.fillText(y.toFixed(1), 2, Y(y) + 3);
    const x = xRange[0] + ((xRange[1] - xRange[0]) * k) / 4;
    ctx.fillText(x.toFixed(x < 10 ? 1 : 0), X(x) - 6, h - 6);
  }
  // Axis names sit inside the plot corners, clear of the tick labels.
  ctx.fillText(xLabel, w - pad.r - ctx.measureText(xLabel).width - 2, h - pad.b - 4);
  if (yLabel) ctx.fillText(yLabel, pad.l + 4, pad.t + 10);

  ctx.save();
  ctx.beginPath();
  ctx.rect(pad.l, pad.t, w - pad.l - pad.r, h - pad.t - pad.b);
  ctx.clip();
  for (const s of series) {
    ctx.strokeStyle = s.color;
    ctx.lineWidth = s.width ?? 1.5;
    ctx.setLineDash(s.dash ?? []);
    ctx.beginPath();
    s.xs.forEach((x, i) => (i ? ctx.lineTo(X(x), Y(s.ys[i])) : ctx.moveTo(X(x), Y(s.ys[i]))));
    ctx.stroke();
  }
  ctx.restore();
}

export function registerToppraPhasePlane(): void {
  if (typeof customElements !== "undefined" && !customElements.get("toppra-phase-plane")) {
    customElements.define("toppra-phase-plane", ToppraPhasePlaneElement);
  }
}
