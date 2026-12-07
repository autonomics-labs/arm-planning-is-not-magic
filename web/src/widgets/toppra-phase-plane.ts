import { GeometricPath, ToppSolution, arcPath2, jointProfiles, solveTopp } from "../core/toppra";
import { linePlot, LineSeries } from "./canvas-kit";
import { Announcer, plotCardCss, themeColors, WIDGET_PALETTE } from "./page-theme";
import { define, Widget } from "./widget";

/**
 * <toppra-phase-plane> — chapter 08 widget: TOPP-RA, live.
 *
 * Left: the s–ṡ phase plane of a 2-joint path, with the maximum velocity curve (no faster is possible
 * anywhere), the backward-pass bound (faster and you can't stop in time), and the time-optimal profile.
 * Right: the joint velocities and accelerations that profile produces, against their limits. What a jerk limit
 * costs is chapter 09's widget, <ruckig-vs-toppra>, on demo 09's path.
 *
 * Embed: <toppra-phase-plane data-preset="chapter08" data-v-max="1" data-a-max="2">  (or "appendixA2")
 *          <img src="figures/08_toppra_phase_profile.png" alt="...">  (fallback, hidden once upgraded)
 *        </toppra-phase-plane>
 */

const PRESETS: Record<string, { vMax: number; aMax: number }> = {
  chapter08: { vMax: 1, aMax: 2 },
  // Appendix A2: the velocity limit out of the way (from about 1.2 rad/s up it costs nothing on this path), so the
  // timing is the acceleration LPs' alone: the forward pass's largest s̈ until it meets the backward pass's bound.
  appendixA2: { vMax: 3, aMax: 2 },
};
const GRID_INTERVALS = 200;

const STYLES = `
  ${WIDGET_PALETTE}
  :host {
    --tp-ctrl: #a8508b; /* reddish purple, 4.8:1 on the panel (WCAG 1.4.11); distinct from the vermillion MVC */
    --tp-j2: #cc79a7;
  }
  :host([data-dark]) {
    --tp-ctrl: #e879f9;
    --tp-j2: #f0abfc;
  }
  ${plotCardCss("phase", 190)}
`;

export class ToppraPhasePlaneElement extends Widget {
  static observedAttributes = ["data-preset", "data-v-max", "data-a-max"];

  private path: GeometricPath = arcPath2();
  private vMax = PRESETS.chapter08.vMax;
  private aMax = PRESETS.chapter08.aMax;
  private solution: ToppSolution | null = null;
  private sliders: Record<"v" | "a", HTMLInputElement> = {} as never;
  private values: Record<"v" | "a", HTMLElement> = {} as never;
  private canvases: Record<"phase" | "vel" | "acc", HTMLCanvasElement> = {} as never;
  private readoutEl!: HTMLElement;
  private announcer!: Announcer;

  constructor() {
    super();
    this.buildDom();
  }

  protected refresh(): void {
    this.applyAttributes();
    this.update();
  }

  protected themeChanged(): void {
    this.update(); // the canvases read CSS colours
  }

  protected stop(): void {
    this.announcer.cancel();
  }

  /** Current limits and results, for tests and debugging. */
  getState(): { vMax: number; aMax: number; duration: number } {
    return { vMax: this.vMax, aMax: this.aMax, duration: this.solution?.duration ?? NaN };
  }

  private applyAttributes(): void {
    const preset = PRESETS[this.getAttribute("data-preset") ?? "chapter08"] ?? PRESETS.chapter08;
    const num = (name: string, fallback: number) => {
      const value = this.numAttr(name);
      return value !== null && value > 0 ? value : fallback;
    };
    this.vMax = num("data-v-max", preset.vMax);
    this.aMax = num("data-a-max", preset.aMax);
    this.sliders.v.value = String(this.vMax);
    this.sliders.a.value = String(this.aMax);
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
              <span><span class="key" style="background:var(--w-hit)"></span>max velocity curve</span>
              <span><span class="key" style="background:var(--tp-ctrl)"></span>can still stop</span>
              <span><span class="key" style="background:var(--w-accent)"></span>time-optimal ṡ</span>
            </div>
            <canvas id="phase" role="img" aria-label="Phase plane: maximum velocity curve, backward-pass bound and the time-optimal path speed"></canvas>
          </div>
          <div class="panel">
            <p class="panel-title">Joint velocities [rad/s] vs time, with ±v_max</p>
            <canvas id="vel" role="img" aria-label="Joint velocities over time with the velocity limit"></canvas>
          </div>
          <div class="panel">
            <p class="panel-title">Joint accelerations [rad/s²] with ±a_max: the jumps are by design</p>
            <canvas id="acc" role="img" aria-label="Joint accelerations over time with the acceleration limit"></canvas>
          </div>
        </div>
        <div class="controls">
          ${this.sliderHtml("v", "v_max (both joints)", "rad/s", 0.2, 3, 0.05)}
          ${this.sliderHtml("a", "a_max (both joints)", "rad/s²", 0.2, 6, 0.1)}
        </div>
        <div class="readout" id="readout"></div>
        <div class="sr" id="announce" role="status" aria-live="polite"></div>
        <div class="prompt"><b>Predict, then try:</b> double <i>v_max</i> from 1 to 2. Will the path take half the time?
          Then put it back and double <i>a_max</i> instead. Watch where the time-optimal curve touches the vermillion
          maximum velocity curve: in the bend, the acceleration limit (q''·ṡ²) caps the speed, and v_max can't help there.</div>
      </div>`;
    for (const key of ["v", "a"] as const) {
      this.sliders[key] = this.root.getElementById(`${key}-slider`) as HTMLInputElement;
      this.values[key] = this.root.getElementById(`${key}-value`) as HTMLElement;
      this.sliders[key].addEventListener("input", () => {
        const value = Number(this.sliders[key].value);
        if (key === "v") this.vMax = value;
        if (key === "a") this.aMax = value;
        this.update();
      });
    }
    for (const id of ["phase", "vel", "acc"] as const) {
      this.canvases[id] = this.root.getElementById(id) as HTMLCanvasElement;
    }
    this.readoutEl = this.root.getElementById("readout") as HTMLElement;
    this.announcer = new Announcer(this.root.getElementById("announce") as HTMLElement);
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
    this.values.v.textContent = `${this.vMax.toFixed(2)} rad/s`;
    this.values.a.textContent = `${this.aMax.toFixed(1)} rad/s²`;
    this.renderReadout();
    this.requestFrame(() => this.draw());
  }

  private renderReadout(): void {
    const sol = this.solution!;
    const accelShare = sol.binding.filter((b) => b === "acceleration").length / sol.binding.length;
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
      `and by the velocity limit on the rest.` + (brakingText ? `<br>${brakingText.replace(/<br>$/, "")}` : "");
    // Screen readers hear the result once the user stops moving a slider, not on every tick (WCAG 4.1.3).
    this.announcer.say(`Path duration ${sol.duration.toFixed(2)} seconds.`);
  }

  private draw(): void {
    const sol = this.solution!;
    const color = themeColors(this).css;

    const sdMvc = sol.xMvc.map(Math.sqrt);
    const yMax = Math.max(...sol.sd, 0.1) * 1.8;
    // The "can still stop" bound is drawn last: while braking, the profile rides on it, and drawn first it hid there.
    plot(this.canvases.phase, color, [0, 1], [0, yMax], "s", "ṡ", [
      { xs: sol.s, ys: sdMvc.map((y) => Math.min(y, yMax * 2)), color: color("--w-hit"), width: 2 },
      { xs: sol.s, ys: sol.sd, color: color("--w-accent"), width: 2.5 },
      { xs: sol.s, ys: sol.xControllable.map(Math.sqrt), color: color("--tp-ctrl"), dash: [5, 4], width: 2 },
    ]);

    const { qd, qdd } = jointProfiles(this.path, sol);
    const limitLines = (limit: number): LineSeries[] => [
      { xs: [0, sol.duration], ys: [limit, limit], color: color("--w-muted"), dash: [4, 4], width: 1 },
      { xs: [0, sol.duration], ys: [-limit, -limit], color: color("--w-muted"), dash: [4, 4], width: 1 },
    ];
    const joint = (rows: number[][], j: number, name: string): LineSeries => ({
      xs: sol.t, ys: rows.map((r) => r[j]), color: color(name), width: 2,
    });
    plot(this.canvases.vel, color, [0, sol.duration], [-this.vMax * 1.25, this.vMax * 1.25], "t [s]", "", [
      ...limitLines(this.vMax), joint(qd, 0, "--w-accent"), joint(qd, 1, "--tp-j2"),
    ]);
    plot(this.canvases.acc, color, [0, sol.duration], [-this.aMax * 1.3, this.aMax * 1.3], "t [s]", "", [
      ...limitLines(this.aMax), joint(qdd, 0, "--w-accent"), joint(qdd, 1, "--tp-j2"),
    ]);

  }
}

function plot(
  canvas: HTMLCanvasElement,
  color: (name: string) => string,
  xRange: [number, number],
  yRange: [number, number],
  xLabel: string,
  yLabel: string,
  series: LineSeries[],
): void {
  linePlot(canvas, { xRange, yRange, xLabel, yLabel, series, gridColor: color("--w-grid"), textColor: color("--w-muted") });
}

export const registerToppraPhasePlane = define("toppra-phase-plane", ToppraPhasePlaneElement);
