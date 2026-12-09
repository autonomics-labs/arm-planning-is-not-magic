import { reference } from "../../fixtures/tracking_controller.json";
import {
  DEMO_DAMPING,
  DEMO_OMEGA,
  TrackingRun,
  TrackingSettings,
  controllerGains,
  delayError,
  resample,
  runTracking,
} from "../core/tracking";
import { linePlot } from "./canvas-kit";
import { Announcer, plotCardCss, themeColors, WIDGET_PALETTE } from "./page-theme";
import { define, Widget } from "./widget";

/**
 * <tracking-controller> — chapter 10 widget: demos/10_tracking_controller.py, live.
 *
 * The base joint of the UR5 (inertia 2 kg m², friction 1 N m s/rad) follows demo 10's TOPP-RA motion under PD
 * feedback, optionally with feedforward, at 1 kHz. Change the feedback bandwidth and damping, the model error,
 * how often the controller gets a waypoint and how late it arrives, and the whole 2-second run is simulated
 * again (about 2000 steps, well under a millisecond). The error plot carries the chapter exercise's
 * delay_error() estimate (peak speed × latency) as a dashed line, so the learner's formula is checked live.
 *
 * Embed: <tracking-controller data-latency="0.03" data-feedforward="false">
 *          <img src="assets/tracking_controller.png" alt="...">  (fallback, hidden once upgraded)
 *        </tracking-controller>
 * Attributes: data-feedforward ("false" turns it off), data-omega, data-damping, data-model-error,
 * data-waypoint-dt, data-latency (seconds, as the demo's flags).
 */

const PLAN = resample(reference); // demo 10's joint-1 motion at 1 kHz, rebuilt once from 10 ms Hermite knots
const DEG = 180 / Math.PI;

const SLIDERS = [
  { key: "omega", label: "Feedback bandwidth ω", ariaLabel: "Feedback bandwidth ω", min: 2, max: 60, step: 1 },
  { key: "damping", label: "Damping ratio ζ (1 = critical)", ariaLabel: "Damping ratio ζ (1 = critical)", min: 0.2, max: 2, step: 0.05 },
  { key: "modelError", label: "Model error (joint heavier by)", ariaLabel: "Model error (joint heavier by)", min: -0.3, max: 0.3, step: 0.05 },
  { key: "waypointDt", label: "Waypoint every", ariaLabel: "Waypoint every", min: 0, max: 0.25, step: 0.01 },
  { key: "latency", label: "Latency", ariaLabel: "Latency", min: 0, max: 0.05, step: 0.005 },
] as const;
type Key = (typeof SLIDERS)[number]["key"];
/** Each slider's name as a screen reader says it, before its value (the visible label is next to the slider). */
const SPOKEN: Record<Key, string> = {
  omega: "feedback bandwidth", damping: "damping ratio", modelError: "model error", waypointDt: "a waypoint every",
  latency: "latency",
};

const DEMO: TrackingSettings = {
  feedforward: true, modelError: 0.1, waypointDt: 0, latency: 0, omega: DEMO_OMEGA, damping: DEMO_DAMPING,
};

const STYLES = `
  ${WIDGET_PALETTE}
  :host { --tc-plan: #64748b; --tc-bound: #8a6100; }   /* --tc-bound: 5.3:1 on the panel (WCAG 1.4.11) */
  :host([data-dark]) { --tc-plan: #94a3b8; --tc-bound: #facc15; }
  ${plotCardCss("error", 200, true)}
  .key.dashed { background: repeating-linear-gradient(90deg, var(--tc-bound) 0 5px, transparent 5px 8px) !important; }
  label.check { justify-content: flex-start; align-items: center; }
  input[type="checkbox"] { width: 18px; height: 18px; accent-color: var(--w-accent); }
  button { font: inherit; font-size: 0.85rem; padding: 4px 10px; border-radius: 6px; border: 1px solid var(--w-border);
           background: var(--w-surface); color: var(--w-fg); cursor: pointer; min-height: 32px; }
  .readout code { font-size: 0.8rem; }
`;

export interface TrackingState extends TrackingSettings {
  maxErrorDeg: number;
  rmsErrorDeg: number;
  kp: number;
  kd: number;
  /** delay_error(peak speed, latency) in degrees: the exercise's estimate of what the latency costs. */
  delayEstimateDeg: number;
  /** The demo command that prints the same max error, or null when the gains aren't the demo's. */
  command: string | null;
}

export class TrackingControllerElement extends Widget {
  static observedAttributes = [
    "data-feedforward", "data-omega", "data-damping", "data-model-error", "data-waypoint-dt", "data-latency",
  ];

  private settings: TrackingSettings = { ...DEMO };
  private run!: TrackingRun;
  private sliders = {} as Record<Key, HTMLInputElement>;
  private shown = {} as Record<Key, HTMLElement>;
  private feedforward!: HTMLInputElement;
  private motion!: HTMLCanvasElement;
  private errorPlot!: HTMLCanvasElement;
  private readout!: HTMLElement;
  private announcer!: Announcer;

  constructor() {
    super();
    this.buildDom();
  }

  protected refresh(): void {
    this.settings = { ...DEMO, feedforward: this.getAttribute("data-feedforward") !== "false" };
    for (const { key, min, max } of SLIDERS) {
      const value = this.numAttr(`data-${key.replace(/[A-Z]/g, (c) => `-${c.toLowerCase()}`)}`);
      if (value !== null) this.settings[key] = Math.min(max, Math.max(min, value));
    }
    this.update();
  }

  protected themeChanged(): void {
    this.requestFrame(() => this.draw());
  }

  protected stop(): void {
    this.announcer.cancel();
  }

  /** The numbers on screen, for tests and debugging. */
  getState(): TrackingState {
    const s = this.settings;
    const { kp, kd } = controllerGains(s.modelError, s.omega, s.damping);
    const demoGains = s.omega === DEMO_OMEGA && s.damping === DEMO_DAMPING;
    return {
      ...s, kp, kd, maxErrorDeg: this.run.maxErrorDeg, rmsErrorDeg: this.run.rmsErrorDeg,
      delayEstimateDeg: delayError(reference.peak_velocity, s.latency) * DEG,
      command: demoGains ? demoCommand(s) : null,
    };
  }

  private buildDom(): void {
    const slider = ({ key, label }: (typeof SLIDERS)[number]) => `
      <div><label for="${key}-slider"><span>${label}</span><b id="${key}-value"></b></label>
      <input id="${key}-slider" type="range" aria-describedby="${key}-value"></div>`;
    this.root.innerHTML = `
      <style>${STYLES}</style>
      <div class="card" role="region" aria-label="Tracking controller: feedforward, feedback, waypoints and latency">
        <div class="title">A controller tracking demo 10's plan: what feedforward, gains, waypoints and latency cost</div>
        <div class="panels">
          <div class="panel error">
            <p class="panel-title">Tracking error of the base joint, |actual − plan| [deg]</p>
            <div class="legend">
              <span><span class="key" style="background:var(--w-hit)"></span>error</span>
              <span><span class="key dashed"></span>delay_error(): peak speed × latency</span>
            </div>
            <canvas id="error" role="img" aria-label="Tracking error of the base joint over the 2-second move"></canvas>
          </div>
          <div class="panel motion">
            <p class="panel-title">Base joint angle [deg] over time [s]</p>
            <div class="legend">
              <span><span class="key" style="background:var(--tc-plan)"></span>plan (TOPP-RA)</span>
              <span><span class="key" style="background:var(--w-accent)"></span>actual</span>
            </div>
            <canvas id="motion" role="img" aria-label="Planned and actual base joint angle over the move"></canvas>
          </div>
        </div>
        <div class="controls">
          <div><label class="check"><input id="ff" type="checkbox"> Feedforward (J·q̈ + b·q̇ of the plan)</label>
            <button id="reset" type="button">Reset to demo 10</button></div>
          ${SLIDERS.map(slider).join("")}
        </div>
        <div class="readout" id="readout"></div>
        <p class="sr" id="announce" role="status" aria-live="polite"></p>
        <div class="prompt"><b>Predict, then try:</b> turn feedforward off. How much feedback bandwidth ω does it take to get
          back under 0.1°? Then add 30 ms of latency: can any gain win it back? (Hint: the dashed line.)</div>
      </div>`;
    for (const s of SLIDERS) {
      const input = this.root.getElementById(`${s.key}-slider`) as HTMLInputElement;
      Object.assign(input, { min: String(s.min), max: String(s.max), step: String(s.step) });
      input.setAttribute("aria-label", s.ariaLabel);
      input.addEventListener("input", () => {
        this.settings[s.key] = Number(input.value);
        this.update();
      });
      this.sliders[s.key] = input;
      this.shown[s.key] = this.root.getElementById(`${s.key}-value`) as HTMLElement;
    }
    this.feedforward = this.root.getElementById("ff") as HTMLInputElement;
    this.feedforward.addEventListener("change", () => {
      this.settings.feedforward = this.feedforward.checked;
      this.update();
    });
    this.root.getElementById("reset")!.addEventListener("click", () => {
      this.settings = { ...DEMO };
      this.update();
    });
    this.motion = this.root.getElementById("motion") as HTMLCanvasElement;
    this.errorPlot = this.root.getElementById("error") as HTMLCanvasElement;
    this.readout = this.root.getElementById("readout") as HTMLElement;
    this.announcer = new Announcer(this.root.getElementById("announce") as HTMLElement);
  }

  private update(): void {
    const s = this.settings;
    this.run = runTracking(reference, s, PLAN);
    this.feedforward.checked = s.feedforward;
    for (const { key } of SLIDERS) {
      const text = formatSetting(key, s[key]);
      this.sliders[key].value = String(s[key]);
      this.sliders[key].setAttribute("aria-valuetext", `${SPOKEN[key]} ${text}`);   // "damping ratio 1.00", not "1.00"
      this.shown[key].textContent = text;
    }
    const st = this.getState();
    this.readout.innerHTML = `
      Max error <b>${st.maxErrorDeg.toFixed(2)}°</b> · RMS (base joint) ${st.rmsErrorDeg.toFixed(2)}° ·
      Kp ${st.kp.toFixed(0)} N·m/rad, Kd ${st.kd.toFixed(1)} N·m·s/rad
      ${s.latency > 0 ? `<br>delay_error(): ${reference.peak_velocity.toFixed(2)} rad/s × ${(s.latency * 1000).toFixed(0)} ms = ${st.delayEstimateDeg.toFixed(2)}°` : ""}
      ${st.command ? `<br>Same run in the terminal: <code>${st.command}</code>` : ""}`;
    const kind = st.maxErrorDeg < 0.1 ? "tight" : st.maxErrorDeg < 1 ? "loose" : "far";
    this.announcer.sayOnChange(kind, `Maximum tracking error ${st.maxErrorDeg.toFixed(2)} degrees`);
    this.requestFrame(() => this.draw());
  }

  private draw(): void {
    const color = themeColors(this).css;
    const { t, plan, actual, errorDeg, maxErrorDeg } = this.run;
    const bound = delayError(reference.peak_velocity, this.settings.latency) * DEG;
    const yMax = niceCeiling(Math.max(maxErrorDeg, bound) * 1.1);
    plot(this.errorPlot, color, t, 0, yMax, yMax / 5, [
      { ys: errorDeg, color: "--w-hit", width: 2 },
      ...(bound > 0 ? [{ ys: new Float64Array([bound, bound]), xs: [0, t[t.length - 1]], color: "--tc-bound", width: 1.5, dash: true }] : []),
    ]);
    const all = [...plan, ...actual].map((v) => v * DEG);
    const lo = Math.floor(Math.min(...all) / 20) * 20, hi = Math.ceil(Math.max(...all) / 20) * 20;
    plot(this.motion, color, t, lo, hi, 20, [
      { ys: plan.map((v) => v * DEG), color: "--tc-plan", width: 3 },
      { ys: actual.map((v) => v * DEG), color: "--w-accent", width: 1.5 },
    ]);
  }
}

function formatSetting(key: Key, v: number): string {
  if (key === "modelError") return `${v > 0 ? "+" : ""}${(v * 100).toFixed(0)} %`;
  if (key === "waypointDt") return v === 0 ? "1 ms (all)" : `${(v * 1000).toFixed(0)} ms`;
  if (key === "latency") return `${(v * 1000).toFixed(0)} ms`;
  return key === "damping" ? v.toFixed(2) : `${v.toFixed(0)} rad/s`;
}

/** The demo 10 command for these settings (gains are not a flag of the demo). */
function demoCommand(s: TrackingSettings): string {
  const flags = [
    s.feedforward ? "" : "--no-feedforward",
    s.waypointDt > 0 ? `--waypoint-dt ${+s.waypointDt.toFixed(3)}` : "",
    s.latency > 0 ? `--latency ${+s.latency.toFixed(3)}` : "",
    Math.abs(s.modelError - 0.1) > 1e-9 ? `--model-error ${+s.modelError.toFixed(2)}` : "",
  ].filter(Boolean);
  return ["python demos/10_tracking_controller.py", ...flags].join(" ");
}

/** The smallest of 1, 2, 5 × 10^k at or above v. */
function niceCeiling(v: number): number {
  const p = 10 ** Math.floor(Math.log10(Math.max(v, 1e-3)));
  return [1, 2, 5, 10].map((m) => m * p).find((c) => c >= v) ?? 10 * p;
}

interface Series {
  ys: ArrayLike<number>;
  xs?: ArrayLike<number>;
  color: string;
  width: number;
  dash?: boolean;
}

/** Line plot of y against t, with y ticks every `yStep` from y0 to y1. */
function plot(canvas: HTMLCanvasElement, color: (name: string) => string, t: Float64Array, y0: number, y1: number,
  yStep: number, series: Series[]): void {
  linePlot(canvas, {
    xRange: [0, t[t.length - 1]],
    yRange: [y0, y1],
    yStep,
    xStep: 0.5,
    defaultWidth: 320,
    defaultHeight: 200,
    pad: { l: 40, r: 8, t: 8, b: 22 },
    font: "11px system-ui, sans-serif",
    gridColor: color("--w-grid"),
    textColor: color("--w-muted"),
    series: series.map((s) => ({ xs: s.xs ?? t, ys: s.ys, color: color(s.color), width: s.width, dash: s.dash ? [5, 4] : [] })),
  });
}

export const registerTrackingController = define("tracking-controller", TrackingControllerElement);
