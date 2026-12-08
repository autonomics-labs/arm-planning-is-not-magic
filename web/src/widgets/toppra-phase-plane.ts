import {
  GeometricPath, ToppSolution, accelerationBetweenGridpoints, arcPath2, jointProfiles, solveTopp,
} from "../core/toppra";
import { linePlot, LineSeries } from "./canvas-kit";
import { Announcer, plotCardCss, themeColors, WIDGET_PALETTE } from "./page-theme";
import { define, ownEntry, Widget } from "./widget";

/**
 * <toppra-phase-plane> — chapter 08 widget: TOPP-RA, live.
 *
 * Left: the s–ṡ phase plane of a 2-joint path, with the maximum velocity curve (no faster is possible
 * anywhere), the backward-pass bound (faster and you can't stop in time), and the time-optimal profile.
 * Right: the joint velocities and accelerations that profile produces, against their limits. What a jerk limit
 * costs is chapter 09's widget, <ruckig-vs-toppra>, on demo 09's path.
 *
 * Embed: <toppra-phase-plane data-preset="chapter08" data-v-max="1" data-a-max="2">
 *          <img src="figures/08_toppra_phase_profile.png" alt="...">  (fallback, hidden once upgraded)
 *        </toppra-phase-plane>
 *
 * data-preset="appendixA2" teaches appendix A2's point instead: TOPP-RA solves 3 small LPs per grid interval, and the
 * limits hold only at the gridpoints where they were solved. It uses a coarse grid (data-intervals, default 8) with a
 * slider for it, draws one dot per gridpoint, and plots the joint accelerations *between* gridpoints too.
 */

interface Preset { vMax: number; aMax: number; intervals: number; gridLesson: boolean }
const PRESETS: Record<string, Preset> = {
  chapter08: { vMax: 1, aMax: 2, intervals: 200, gridLesson: false },
  // Appendix A2: 8 intervals, 24 LPs. The velocity limit is out of the way (3 rad/s), so every LP is about the
  // acceleration limit, which holds at the 9 gridpoints and is exceeded by up to 96 % between them (in the bend).
  appendixA2: { vMax: 3, aMax: 2, intervals: 8, gridLesson: true },
};
const ACC_TITLE = {
  chapter: "Joint accelerations [rad/s²] with ±a_max: the jumps are by design",
  grid: "Joint accelerations [rad/s²], between gridpoints too; dots: where an LP was solved",
};
const PROMPT = {
  chapter: `<b>Predict, then try:</b> double <i>v_max</i> from 1 to 2. Will the path take half the time?
    Then put it back and double <i>a_max</i> instead. Watch where the time-optimal curve touches the vermillion
    maximum velocity curve: in the bend, the acceleration limit (q''·ṡ²) caps the speed, and v_max can't help there.`,
  grid: `<b>Predict, then try:</b> at 8 intervals the LPs keep both joints within a_max at every dot. Slide the grid to
    64. Which changes more: the path's duration, or how far joint 2 goes over a_max between the dots?`,
};
const GRID_CHOICES = [4, 6, 8, 12, 16, 24, 32, 64, 100, 200]; // the A2 slider's grid sizes (intervals)
const LPS_PER_INTERVAL = 3; // TOPP-RA: 2 in the backward pass, 1 in the forward pass (counted in real toppra)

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
  static observedAttributes = ["data-preset", "data-v-max", "data-a-max", "data-intervals"];

  private path: GeometricPath = arcPath2();
  private vMax = PRESETS.chapter08.vMax;
  private aMax = PRESETS.chapter08.aMax;
  private intervals = PRESETS.chapter08.intervals;
  private gridLesson = false;
  private between: ReturnType<typeof accelerationBetweenGridpoints> | null = null;
  private gridSlider: HTMLInputElement | null = null; // only while the A2 preset is on: chapter 08 has no grid slider
  private gridValue: HTMLElement | null = null;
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
  getState(): {
    vMax: number; aMax: number; duration: number;
    intervals: number; lps: number; maxAccAtGridpoints: number; maxAccBetween: number;
  } {
    return {
      vMax: this.vMax,
      aMax: this.aMax,
      duration: this.solution?.duration ?? NaN,
      intervals: this.intervals,
      lps: LPS_PER_INTERVAL * this.intervals,
      maxAccAtGridpoints: this.between?.maxAtGridpoints ?? NaN,
      maxAccBetween: this.between?.maxBetween ?? NaN,
    };
  }

  private applyAttributes(): void {
    const preset = ownEntry(PRESETS, this.getAttribute("data-preset") ?? "chapter08") ?? PRESETS.chapter08;
    const num = (name: string, fallback: number) => {
      const value = this.numAttr(name);
      return value !== null && value > 0 ? value : fallback;
    };
    this.vMax = num("data-v-max", preset.vMax);
    this.aMax = num("data-a-max", preset.aMax);
    this.gridLesson = preset.gridLesson;
    const intervals = Math.round(num("data-intervals", preset.intervals));
    this.intervals = Math.min(Math.max(intervals, 2), 400);
    this.showGridControl(this.gridLesson);
    if (this.gridSlider) this.gridSlider.value = String(nearestChoice(this.intervals));
    this.root.getElementById("acc-title")!.textContent = this.gridLesson ? ACC_TITLE.grid : ACC_TITLE.chapter;
    this.root.getElementById("prompt")!.innerHTML = this.gridLesson ? PROMPT.grid : PROMPT.chapter;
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
            <p class="panel-title" id="acc-title">${ACC_TITLE.chapter}</p>
            <canvas id="acc" role="img" aria-label="Joint accelerations over time with the acceleration limit"></canvas>
          </div>
        </div>
        <div class="controls">
          ${this.sliderHtml("v", "v_max (both joints)", "rad/s", 0.2, 3, 0.05)}
          ${this.sliderHtml("a", "a_max (both joints)", "rad/s²", 0.2, 6, 0.1)}
        </div>
        <div class="readout" id="readout"></div>
        <div class="sr" id="announce" role="status" aria-live="polite"></div>
        <div class="prompt" id="prompt">${PROMPT.chapter}</div>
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

  /** Add or remove appendix A2's grid slider (a hidden control would still be in the page, at 0 px). */
  private showGridControl(show: boolean): void {
    const existing = this.root.getElementById("grid-control");
    if (!show) {
      existing?.remove();
      this.gridSlider = this.gridValue = null;
      return;
    }
    if (existing) return;
    const control = document.createElement("div");
    control.id = "grid-control";
    control.innerHTML = `<label for="grid-slider"><span>Grid intervals (3 LPs each)</span><b id="grid-value"></b></label>
      <input id="grid-slider" type="range" min="0" max="${GRID_CHOICES.length - 1}" step="1" aria-label="Grid intervals">`;
    this.root.querySelector(".controls")!.append(control);
    this.gridSlider = control.querySelector("input")!;
    this.gridValue = control.querySelector("b")!;
    this.gridSlider.addEventListener("input", () => {
      this.intervals = GRID_CHOICES[Number(this.gridSlider!.value)];
      this.update();
    });
  }

  private sliderHtml(key: string, label: string, unit: string, min: number, max: number, step: number): string {
    return `<div><label for="${key}-slider"><span>${label}</span><b id="${key}-value"></b></label>
      <input id="${key}-slider" type="range" min="${min}" max="${max}" step="${step}" aria-label="${label} in ${unit}"></div>`;
  }

  /** Recompute (cheap: a few milliseconds) and redraw on the next frame. */
  private update(): void {
    const v = [this.vMax, this.vMax];
    const a = [this.aMax, this.aMax];
    this.solution = solveTopp(this.path, this.intervals, v, a);
    this.between = accelerationBetweenGridpoints(this.path, this.solution);
    this.values.v.textContent = `${this.vMax.toFixed(2)} rad/s`;
    this.values.a.textContent = `${this.aMax.toFixed(1)} rad/s²`;
    // a screen reader speaks the value with its unit, not a bare number
    this.sliders.v.setAttribute("aria-valuetext", `v max ${this.vMax.toFixed(2)} radians per second`);
    this.sliders.a.setAttribute("aria-valuetext", `a max ${this.aMax.toFixed(1)} radians per second squared`);
    const lps = `${LPS_PER_INTERVAL * this.intervals} LPs`;
    if (this.gridValue) this.gridValue.textContent = `${this.intervals} (${lps})`;
    this.gridSlider?.setAttribute("aria-valuetext", `${this.intervals} intervals, ${lps}`);
    this.renderReadout();
    this.requestFrame(() => this.draw());
  }

  private renderReadout(): void {
    const sol = this.solution!;
    if (this.gridLesson) {
      const b = this.between!;
      const over = (b.maxBetween / this.aMax - 1) * 100;
      const n = this.intervals;
      this.readoutEl.innerHTML =
        `<b>${n} intervals: TOPP-RA solves ${LPS_PER_INTERVAL * n} small LPs</b> (2 per gridpoint going backward, ` +
        `1 going forward). Path duration <b>${sol.duration.toFixed(2)} s</b>.<br>` +
        `At the ${n + 1} gridpoints (dots) every joint stays within a_max: at most ${b.maxAtGridpoints.toFixed(2)} ` +
        `rad/s². Between them, where no LP looked, the motion those answers describe reaches ` +
        `<b>${b.maxBetween.toFixed(2)} rad/s²</b>` +
        (over > 0.5 ? ` (${over.toFixed(0)} % over).` : `, within the limit.`) +
        ` More gridpoints, more LPs, a smaller overshoot.`;
      this.announcer.say(`${n} intervals, ${LPS_PER_INTERVAL * n} LPs: duration ${sol.duration.toFixed(2)} seconds; ` +
        `between gridpoints the joints reach ${b.maxBetween.toFixed(2)} radians per second squared, limit ` +
        `${this.aMax.toFixed(1)}.`);
      return;
    }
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
      ...(this.gridLesson ? [{ xs: sol.s, ys: sol.sd, color: color("--w-accent"), width: 0, markers: 3.5 }] : []),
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
    if (this.gridLesson) {
      // Between the gridpoints too, with a dot where each LP was solved: the limit holds at the dots only.
      const b = this.between!;
      const yMaxAcc = Math.max(this.aMax * 1.3, b.maxBetween * 1.1);
      plot(this.canvases.acc, color, [0, sol.duration], [-yMaxAcc, yMaxAcc], "t [s]", "", [
        ...limitLines(this.aMax),
        { xs: b.t, ys: b.qdd.map((r) => r[0]), color: color("--w-accent"), width: 2 },
        { xs: b.t, ys: b.qdd.map((r) => r[1]), color: color("--tp-j2"), width: 2 },
        { xs: sol.t.slice(0, -1), ys: qdd.slice(0, -1).map((r) => r[0]), color: color("--w-accent"), width: 0, markers: 3 },
        { xs: sol.t.slice(0, -1), ys: qdd.slice(0, -1).map((r) => r[1]), color: color("--tp-j2"), width: 0, markers: 3 },
      ]);
    } else {
      plot(this.canvases.acc, color, [0, sol.duration], [-this.aMax * 1.3, this.aMax * 1.3], "t [s]", "", [
        ...limitLines(this.aMax), joint(qdd, 0, "--w-accent"), joint(qdd, 1, "--tp-j2"),
      ]);
    }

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

/** The A2 slider position whose grid size is closest to `intervals`. */
function nearestChoice(intervals: number): number {
  let best = 0;
  GRID_CHOICES.forEach((n, i) => { if (Math.abs(n - intervals) < Math.abs(GRID_CHOICES[best] - intervals)) best = i; });
  return best;
}
