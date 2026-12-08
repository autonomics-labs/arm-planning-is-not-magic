import fixture from "../../fixtures/ruckig_vs_toppra.json";
import { ruckigWaypoints, RuckigTiming } from "../core/toppra";
import { linePlot, LineSeries, strokePath } from "./canvas-kit";
import { Announcer, plotCardCss, themeColors, WIDGET_PALETTE } from "./page-theme";
import { define, ownEntry, Widget } from "./widget";

/**
 * <ruckig-vs-toppra> — chapter 09 widget: demos/09_toppra_vs_ruckig.py, live.
 *
 * The misconception: "Ruckig is TOPP-RA with a jerk limit." They solve different problems. TOPP-RA times the path it
 * is given as one curve and flies through q_mid; this repo's Ruckig wrapper goes from here to there, from rest to
 * rest along each straight segment, so it stops at q_mid, and it ramps its acceleration instead of jumping. The
 * readout splits Ruckig's extra time into those two causes, as the chapter's figure caption does.
 *
 * Python is the source of truth: web/fixtures/ruckig_vs_toppra.json holds demo 09's TOPP-RA timings (joint 4,
 * exact from the parameterizer) and the real Ruckig durations for j_max = 1, 5 and 1000. Ruckig is recomputed here
 * for any j_max (core/toppra.ts: ruckigWaypoints, one scurve() per segment) and tested against those.
 *
 * Embed: <ruckig-vs-toppra data-preset="chapter09"><em>…fallback…</em></ruckig-vs-toppra>  (data-j-max="N" overrides)
 */

const J = fixture.joint;                                   // joint 4: demo 09's largest move
const SIX = <T>(x: T) => Array.from({ length: 6 }, () => x);
const V = SIX(fixture.v_max), A = SIX(fixture.a_max);
const DEMO_J = 5;                                          // demo 09's --j-max default
const LOG_MIN = 0, LOG_MAX = 3;                            // j_max from 1 to 1000 rad/s³: the chapter's two Break-its
const TOPP = fixture.topp_one_curve;
/** Named starting points, like the other widgets' data-preset: demo 09's default and the chapter's two Break-its.
 * An explicit data-j-max wins; an unknown name falls back to chapter09. */
const PRESETS: Record<string, { jMax: number }> = {
  chapter09: { jMax: DEMO_J },
  "chapter09-break-it-1": { jMax: 1000 },   // jerk nearly free: Ruckig takes TOPP-RA's time with the same stop
  "chapter09-break-it-2": { jMax: 1 },      // a very gentle jerk limit: a_max never binds
};
/** j_max as it is shown (0.1 below 10, whole numbers above), so the readout, the announcement and the terminal
 * command all name the j_max the numbers were computed with: `--j-max N` reproduces them exactly. */
const shownJ = (j: number) => (j < 10 ? Math.round(j * 10) / 10 : Math.round(j));
const TOPP_T = TOPP.qd.map((_, i) => Math.min(i * TOPP.dt, TOPP.duration));
const STOP = fixture.topp_stop_at_q_mid;

export interface RuckigVsToppraState {
  jMax: number;
  ruckig: number;
  toppOneCurve: number;
  toppStop: number;
  /** Seconds of Ruckig's extra time over TOPP-RA's one curve that the stop at q_mid costs, and the jerk limit. */
  stopCost: number;
  jerkCost: number;
  ruckigPeakAcc: number;
  command: string;
}

const STYLES = `
  ${WIDGET_PALETTE}
  :host { --rt-topp: #64748b; --rt-mid: #8a6100; }          /* --rt-mid: 5.3:1 on the panel (WCAG 1.4.11) */
  :host([data-dark]) { --rt-topp: #94a3b8; --rt-mid: #facc15; }
  ${plotCardCss("vel", 190)}
  .key.dashed { background: repeating-linear-gradient(90deg, var(--rt-topp) 0 5px, transparent 5px 8px) !important; }
  button { font: inherit; font-size: 0.85rem; padding: 4px 10px; border-radius: 6px; border: 1px solid var(--w-border);
           background: var(--w-surface); color: var(--w-fg); cursor: pointer; min-height: 32px; }
  table { border-collapse: collapse; margin: 4px 0; }
  td, th { padding: 2px 10px 2px 0; text-align: left; font-weight: normal; }
  td.n { text-align: right; }
  table { font-size: 0.82rem; }
  th[scope="row"] { min-width: 5.2em; }   /* two lines on a phone, not four */
  .readout { overflow-x: auto; }
  .readout code { font-size: 0.8rem; }
`;

export class RuckigVsToppraElement extends Widget {
  static observedAttributes = ["data-preset", "data-j-max"];

  private jMax = DEMO_J;
  private ruckig!: RuckigTiming;
  private slider!: HTMLInputElement;
  private shown!: HTMLElement;
  private vel!: HTMLCanvasElement;
  private acc!: HTMLCanvasElement;
  private readout!: HTMLElement;
  private announcer!: Announcer;

  constructor() {
    super();
    this.buildDom();
  }

  protected refresh(): void {
    const preset = ownEntry(PRESETS, this.getAttribute("data-preset") ?? "chapter09") ?? PRESETS.chapter09;
    const j = this.numAttr("data-j-max");
    this.jMax = j !== null && j > 0 ? shownJ(Math.min(10 ** LOG_MAX, Math.max(10 ** LOG_MIN, j))) : preset.jMax;
    this.update(false);
  }

  protected themeChanged(): void {
    this.requestFrame(() => this.draw());
  }

  protected stop(): void {
    this.announcer.cancel();
  }

  /** The numbers on screen, for tests and debugging. */
  getState(): RuckigVsToppraState {
    const ruckig = this.ruckig.duration;
    const stopCost = STOP.duration - TOPP.duration;
    let peak = 0;
    for (const seg of this.ruckig.segments) {
      for (let i = 0; i <= 400; i++) peak = Math.max(peak, Math.abs(seg.profile.at((i / 400) * seg.profile.duration).a));
    }
    return {
      jMax: this.jMax, ruckig, toppOneCurve: TOPP.duration, toppStop: STOP.duration, stopCost,
      jerkCost: ruckig - TOPP.duration - stopCost, ruckigPeakAcc: peak,
      command: `python demos/09_toppra_vs_ruckig.py${this.jMax === DEMO_J ? "" : ` --j-max ${this.jMax}`}`,
    };
  }

  private buildDom(): void {
    this.root.innerHTML = `
      <style>${STYLES}</style>
      <div class="card" role="region" aria-label="Ruckig and TOPP-RA timing the same three-waypoint path">
        <div class="title">Demo 09, live: TOPP-RA flies through q_mid, Ruckig stops there and ramps its acceleration</div>
        <div class="panels">
          <div class="panel vel">
            <p class="panel-title">Joint 4 velocity [rad/s] over time [s]</p>
            <div class="legend">
              <span><span class="key dashed"></span>TOPP-RA, one curve</span>
              <span><span class="key" style="background:var(--w-accent)"></span>Ruckig</span>
              <span><span class="key" style="background:var(--rt-mid)"></span>Ruckig reaches q_mid</span>
            </div>
            <canvas id="vel" role="img" aria-label="Joint 4 velocity: TOPP-RA never stops; Ruckig stops at the middle waypoint"></canvas>
          </div>
          <div class="panel acc">
            <p class="panel-title">Joint 4 acceleration [rad/s²], with ±a_max</p>
            <canvas id="acc" role="img" aria-label="Joint 4 acceleration: TOPP-RA's jumps, Ruckig's ramps"></canvas>
          </div>
        </div>
        <div class="controls">
          <div><label for="j-slider"><span>Ruckig's jerk limit j_max</span><b id="j-value"></b></label>
            <input id="j-slider" type="range" min="${LOG_MIN}" max="${LOG_MAX}" step="0.01"
              aria-label="Ruckig's jerk limit, on a log scale" aria-describedby="j-value"></div>
          <div><button id="reset" type="button">Reset to demo 09 (j_max ${DEMO_J})</button></div>
        </div>
        <div class="readout" id="readout" tabindex="0" role="region" aria-label="Timings and the terminal command"></div>
        <p class="sr" id="announce" role="status" aria-live="polite"></p>
        <div class="prompt"><b>Predict, then try:</b> Ruckig takes about twice as long here. How much of that is the jerk
          limit, and how much is the stop at q_mid? Then slide j_max to 1000: what is left?</div>
      </div>`;
    this.slider = this.root.getElementById("j-slider") as HTMLInputElement;
    this.shown = this.root.getElementById("j-value") as HTMLElement;
    this.slider.addEventListener("input", () => {
      this.jMax = shownJ(10 ** Number(this.slider.value));
      this.update(true);
    });
    this.root.getElementById("reset")!.addEventListener("click", () => {
      this.jMax = DEMO_J;
      this.update(true);
    });
    this.vel = this.root.getElementById("vel") as HTMLCanvasElement;
    this.acc = this.root.getElementById("acc") as HTMLCanvasElement;
    this.readout = this.root.getElementById("readout") as HTMLElement;
    this.announcer = new Announcer(this.root.getElementById("announce") as HTMLElement);
  }

  private update(announce: boolean): void {
    this.ruckig = ruckigWaypoints(fixture.path, V, A, SIX(this.jMax));
    const st = this.getState();
    const jText = `${st.jMax < 10 ? st.jMax.toFixed(1) : st.jMax.toFixed(0)} rad/s³`;
    // Only when the slider doesn't already stand for this j_max: an arrow key moves it by 0.01 in log10, less than
    // the shown rounding near 1 and 10-22, and writing the rounded value back undid every such step.
    if (shownJ(10 ** Number(this.slider.value)) !== st.jMax) this.slider.value = String(Math.log10(st.jMax));
    this.slider.setAttribute("aria-valuetext", jText);
    this.shown.textContent = jText;
    const s = (x: number) => `${x.toFixed(2)} s`;
    this.readout.innerHTML = `
      <table>
        <tr><th scope="col">timing</th><th scope="col">duration</th><th scope="col">peak |acc|</th><th scope="col">jerk</th></tr>
        <tr><th scope="row">TOPP-RA, one curve</th><td class="n">${s(st.toppOneCurve)}</td><td class="n">${TOPP.peak_acc.toFixed(2)}</td><td>∞</td></tr>
        <tr><th scope="row">TOPP-RA, stop at q_mid</th><td class="n">${s(st.toppStop)}</td><td class="n">${STOP.peak_acc.toFixed(2)}</td><td>∞</td></tr>
        <tr><th scope="row"><b>Ruckig</b></th><td class="n"><b>${s(st.ruckig)}</b></td><td class="n">${st.ruckigPeakAcc.toFixed(2)}</td><td>≤ ${jText}</td></tr>
      </table>
      Ruckig's extra ${s(st.ruckig - st.toppOneCurve)}: <b>${s(st.stopCost)}</b> for the stop at q_mid,
      <b>${s(Math.max(st.jerkCost, 0))}</b> for the jerk limit.
      <br>Same run in the terminal: <code>${st.command}</code>. Its peaks are estimated from samples 5 ms apart, so they
      can read about 1 % off these exact ones: at its default j_max of 5, Ruckig's 1.71 rad/s² prints as 1.69.`;
    if (announce) this.announcer.say(`Ruckig ${st.ruckig.toFixed(2)} seconds: ${st.stopCost.toFixed(2)} for the stop at q mid, ` +
      `${Math.max(st.jerkCost, 0).toFixed(2)} for the jerk limit`);
    this.requestFrame(() => this.draw());
  }

  private draw(): void {
    const color = themeColors(this).css;
    const tEnd = Math.max(this.ruckig.duration, TOPP.duration);
    const times = Array.from({ length: 300 }, (_, i) => (i / 299) * tEnd);
    const states = times.map((t) => this.ruckig.at(t));
    const qMid = this.ruckig.segments[1]?.t0 ?? 0;
    const opts = (yMax: number, yStep: number, series: LineSeries[]) => ({
      xRange: [0, tEnd] as [number, number], yRange: [-yMax, yMax] as [number, number], yStep,   // steps that print exactly
      defaultHeight: 190, defaultWidth: 320, pad: { l: 40, r: 8, t: 8, b: 22 }, font: "11px system-ui, sans-serif",
      xLabel: "t [s]", gridColor: color("--w-grid"), textColor: color("--w-muted"), series,
    });
    const topp = (ys: number[]): LineSeries => ({ xs: TOPP_T, ys, color: color("--rt-topp"), width: 2, dash: [5, 4] });
    const ruck = (pick: (s: { qd: number[]; qdd: number[] }) => number): LineSeries =>
      ({ xs: times, ys: states.map(pick), color: color("--w-accent"), width: 2.5 });
    const marker = (frame: ReturnType<typeof linePlot>, y: number) => {
      if (frame) strokePath(frame.ctx, [[frame.X(qMid), frame.Y(-y)], [frame.X(qMid), frame.Y(y)]], color("--rt-mid"), 1.5, [3, 3]);
    };
    marker(linePlot(this.vel, opts(fixture.v_max, 0.5, [topp(TOPP.qd), ruck((s) => s.qd[J])])), fixture.v_max);
    const a = fixture.a_max;
    const limits: LineSeries[] = [a, -a].map((y) =>
      ({ xs: [0, tEnd], ys: [y, y], color: color("--w-muted"), width: 1, dash: [2, 3] }));
    marker(linePlot(this.acc, opts(a + 1, 1, [...limits, topp(TOPP.qdd), ruck((s) => s.qdd[J])])), a + 1);
  }
}

export const registerRuckigVsToppra = define("ruckig-vs-toppra", RuckigVsToppraElement);
