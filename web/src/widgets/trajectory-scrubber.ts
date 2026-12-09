import fixture from "../../fixtures/trajectory_scrubber.json";
import { Planar2LinkArm, Vec2 } from "../core/planar2link";
import { arcPath2, cubicProgress } from "../core/toppra";
import { disk, hiDpi2d, linePlot, strokePath } from "./canvas-kit";
import { Announcer, plotCardCss, themeColors, WIDGET_PALETTE } from "./page-theme";
import { define, Widget } from "./widget";

/**
 * <trajectory-scrubber> — chapter 07 widget: one path, three timings. "More waypoints make the robot slower" is the
 * misconception (docs/07 section 6). Waypoints are geometry: the same arc resampled at 10, 20 or 80 waypoints takes
 * the same time when it is timed as one curve, and grows with every waypoint only if the timer stops at each one.
 * Scaling the speed uniformly (section 5) is safe but slower than time-optimal.
 *
 * Python is the source of truth: web/fixtures/trajectory_scrubber.json holds the timings from the
 * ToppraTimeParameterizer that demos/07_plan_and_time.py uses (its default limits, --mode smooth|stop_at_waypoints),
 * on the 2-link arc of web/fixtures/toppra.json, as s(t) every `dt` seconds. The widget plays them back; the uniform
 * timing it computes itself (core/toppra.ts), tested against the fixture.
 *
 * Embed: <trajectory-scrubber data-waypoints="20" data-timing="one"><em>…fallback…</em></trajectory-scrubber>
 * Attributes: data-waypoints (10, 20 or 80), data-timing (one, stop or uniform).
 */

type Timing = "one" | "stop" | "uniform";
const TIMINGS: { key: Timing; label: string }[] = [
  { key: "one", label: "One curve (TOPP-RA)" },
  { key: "stop", label: "Stop at every waypoint" },
  { key: "uniform", label: "Scale the speed uniformly" },
];
const WAYPOINTS = fixture.waypoints as number[];
const ARC = arcPath2(fixture.path.a0, fixture.path.a1);
const ARM = new Planar2LinkArm(); // the 2-link arm of chapters 01 and 05 (l1 = 1, l2 = 0.8)

/** s(t) of a timing stored every fixture.dt seconds (the last sample is the end of the motion, s = 1). */
function sAt(series: number[], duration: number, t: number): number {
  if (t >= duration) return 1;
  const x = Math.max(t, 0) / fixture.dt;
  const i = Math.min(Math.floor(x), series.length - 2);
  return series[i] + (series[i + 1] - series[i]) * Math.min(x - i, 1);
}

export interface ScrubberState {
  waypoints: number;
  timing: Timing;
  t: number;
  s: number;
  duration: number;
  durations: Record<Timing, number>;
  playing: boolean;
}

const STYLES = `
  ${WIDGET_PALETTE}
  :host { --ts-other: #7f8ea3; --ts-wp: #475569; }   /* >= 3:1 on --w-surface (WCAG 1.4.11): the track and curves */
  :host([data-dark]) { --ts-other: #64748b; --ts-wp: #94a3b8; }
  ${plotCardCss("timing", 210, true)}
  .choices { display: flex; flex-wrap: wrap; gap: 6px; }
  .group-label { font-size: 0.85rem; margin-bottom: 4px; }
  button { font: inherit; font-size: 0.85rem; padding: 4px 10px; border-radius: 6px; border: 1px solid var(--w-border);
           background: var(--w-surface); color: var(--w-fg); cursor: pointer; min-height: 32px; min-width: 32px; }
  button[aria-pressed="true"] { background: var(--w-accent); border-color: var(--w-accent); color: var(--w-bg); }
  .readout code { font-size: 0.8rem; }
`;

export class TrajectoryScrubberElement extends Widget {
  static observedAttributes = ["data-waypoints", "data-timing"];

  private waypoints = 20;
  private timing: Timing = "one";
  private t = 0;
  private playing = false;
  private playFrame: number | null = null;
  private slider!: HTMLInputElement;
  private shown!: HTMLElement;
  private play!: HTMLButtonElement;
  private buttons = new Map<string, HTMLButtonElement>();
  private arm!: HTMLCanvasElement;
  private joint!: HTMLCanvasElement;
  private timingPlot!: HTMLCanvasElement;
  private readout!: HTMLElement;
  private announcer!: Announcer;

  constructor() {
    super();
    this.buildDom();
  }

  protected refresh(): void {
    const n = this.numAttr("data-waypoints");
    this.waypoints = n !== null && WAYPOINTS.includes(n) ? n : 20;
    const timing = this.getAttribute("data-timing");
    this.timing = TIMINGS.some((x) => x.key === timing) ? (timing as Timing) : "one";
    this.t = 0;
    this.update();
  }

  protected themeChanged(): void {
    this.requestFrame(() => this.draw());
  }

  protected stop(): void {
    this.pause();
    this.announcer.cancel();
  }

  /** Every timing's duration for the current waypoint count, from the fixture (uniform: computed, tested equal). */
  durations(n = this.waypoints): Record<Timing, number> {
    return {
      one: fixture.one_curve.durations[String(n) as "20"],
      stop: fixture.stop_at_waypoints[String(n) as "20"].duration,
      uniform: fixture.uniform.duration,
    };
  }

  /** Progress s along the path at time t under a timing (the selected one by default). */
  progress(t = this.t, timing = this.timing): number {
    const d = this.durations();
    if (timing === "uniform") return cubicProgress(t, d.uniform);
    const series = timing === "one" ? fixture.one_curve.s : fixture.stop_at_waypoints[String(this.waypoints) as "20"].s;
    return sAt(series, d[timing], t);
  }

  /** The numbers on screen, for tests and debugging. */
  getState(): ScrubberState {
    const durations = this.durations();
    return { waypoints: this.waypoints, timing: this.timing, t: this.t, s: this.progress(), playing: this.playing,
      duration: durations[this.timing], durations };
  }

  private buildDom(): void {
    const choice = (group: string, value: string, label: string) =>
      `<button type="button" data-group="${group}" data-value="${value}" aria-pressed="false">${label}</button>`;
    this.root.innerHTML = `
      <style>${STYLES}</style>
      <div class="card" role="region" aria-label="Trajectory scrubber: one path, timed three ways">
        <div class="title">One path, three timings: do more waypoints make the arm slower?</div>
        <div class="panels">
          <div class="panel timing">
            <p class="panel-title">The timing: path parameter s against time t [s]</p>
            <div class="legend">
              <span><span class="key" style="background:var(--w-accent)"></span>selected timing</span>
              <span><span class="key" style="background:var(--ts-other)"></span>the other two</span>
            </div>
            <canvas id="timing" role="img" aria-label="Path parameter s against time for the three timings"></canvas>
          </div>
          <div class="panel arm">
            <p class="panel-title">The path: the arm and its tool's track, with the waypoints</p>
            <canvas id="arm" role="img" aria-label="The 2-link arm at the scrubbed time, on its tool's track"></canvas>
          </div>
          <div class="panel joint">
            <p class="panel-title">The same path in joint space: q2 against q1 [rad]</p>
            <canvas id="joint" role="img" aria-label="The path in joint space with its waypoints and the current point"></canvas>
          </div>
        </div>
        <div class="controls">
          <div><label for="t-slider"><span>Time</span><b id="t-value"></b></label>
            <input id="t-slider" type="range" min="0" step="0.01" aria-label="Time along the motion" aria-describedby="t-value">
            <button id="play" type="button">Play</button></div>
          <div role="group" aria-label="Waypoints"><div class="group-label">Waypoints (same geometry)</div>
            <div class="choices">${WAYPOINTS.map((n) => choice("waypoints", String(n), String(n))).join("")}</div></div>
          <div role="group" aria-label="Timing"><div class="group-label">Timing</div>
            <div class="choices">${TIMINGS.map((x) => choice("timing", x.key, x.label)).join("")}</div></div>
        </div>
        <div class="readout" id="readout"></div>
        <p class="sr" id="announce" role="status" aria-live="polite"></p>
        <div class="prompt"><b>Predict, then try:</b> go from 10 to 80 waypoints. Which of the three durations changes,
          and why does only that one?</div>
      </div>`;
    this.slider = this.root.getElementById("t-slider") as HTMLInputElement;
    this.shown = this.root.getElementById("t-value") as HTMLElement;
    this.slider.addEventListener("input", () => {
      this.pause();
      // The slider moves in 0.01 s steps but ends at the exact duration, so a browser snaps its last stop just below
      // it (2.20 of 2.2013 s): that last stop is the end, or Play would stop again at once instead of starting over.
      const value = Number(this.slider.value), end = this.durations()[this.timing];
      this.t = value > end - 0.01 ? end : value;
      this.update();
    });
    this.play = this.root.getElementById("play") as HTMLButtonElement;
    this.play.addEventListener("click", () => (this.playing ? this.pause() : this.start()));
    for (const button of this.root.querySelectorAll<HTMLButtonElement>("button[data-group]")) {
      this.buttons.set(`${button.dataset.group}:${button.dataset.value}`, button);
      button.addEventListener("click", () => {
        if (button.dataset.group === "waypoints") this.waypoints = Number(button.dataset.value);
        else this.timing = button.dataset.value as Timing;
        this.t = Math.min(this.t, this.durations()[this.timing]);
        this.update();
      });
    }
    this.arm = this.root.getElementById("arm") as HTMLCanvasElement;
    this.joint = this.root.getElementById("joint") as HTMLCanvasElement;
    this.timingPlot = this.root.getElementById("timing") as HTMLCanvasElement;
    this.readout = this.root.getElementById("readout") as HTMLElement;
    this.announcer = new Announcer(this.root.getElementById("announce") as HTMLElement);
  }

  /** Play from the scrubbed time (from the start if at the end), in real time. Only ever started by a click. */
  private start(): void {
    if (this.t >= this.durations()[this.timing]) this.t = 0;
    this.playing = true;
    let last: number | null = null;
    const step = (now: number) => {
      const duration = this.durations()[this.timing];   // read every frame: a timing or waypoint click may change it
      this.t = Math.min(this.t + (last === null ? 0 : (now - last) / 1000), duration);
      last = now;
      this.update();
      if (this.t >= duration) this.pause();
      else this.playFrame = requestAnimationFrame(step);
    };
    this.playFrame = requestAnimationFrame(step);
    this.update();
  }

  private pause(): void {
    if (this.playFrame !== null) cancelAnimationFrame(this.playFrame);
    this.playFrame = null;
    if (this.playing) {
      this.playing = false;
      this.update();
    }
  }

  private update(): void {
    const st = this.getState();
    for (const [id, button] of this.buttons) {
      const [group, value] = id.split(":");
      button.setAttribute("aria-pressed", String(group === "waypoints" ? Number(value) === st.waypoints : value === st.timing));
    }
    this.slider.max = String(st.duration);   // exact, so the slider's end is the end of the motion
    this.slider.value = String(st.t);
    const timeText = `${st.t.toFixed(2)} s of ${st.duration.toFixed(2)} s`;
    this.slider.setAttribute("aria-valuetext", timeText);
    this.shown.textContent = timeText;
    this.play.textContent = st.playing ? "Pause" : "Play";   // its name says what it does, as in the other widgets
    const d = st.durations;
    const cell = (key: Timing, text: string) => (key === st.timing ? `<b>${text}</b>` : text);
    this.readout.innerHTML = `
      <b>${st.waypoints} waypoints</b> · ${cell("one", `one curve ${d.one.toFixed(2)} s`)} ·
      ${cell("stop", `stop at each ${d.stop.toFixed(2)} s`)} · ${cell("uniform", `uniform scaling ${d.uniform.toFixed(2)} s`)}
      <br>Same limits as <code>python demos/07_plan_and_time.py</code> (v_max ${fixture.v_max} rad/s,
      a_max ${fixture.a_max} rad/s²)${st.timing === "stop" ? "; on the UR5: <code>--mode stop_at_waypoints</code>" : ""}`;
    // Every update: the kind changes only when the choice does, so the state at load is primed, every choice after it is
    // announced (the first one included), and scrubbing or playing says nothing.
    const label = TIMINGS.find((x) => x.key === st.timing)!.label.toLowerCase();
    this.announcer.sayOnChange(`${st.waypoints}:${st.timing}`,
      `${st.waypoints} waypoints, ${label}: ${st.duration.toFixed(2)} seconds`);
    this.requestFrame(() => this.draw());
  }

  private draw(): void {
    const color = themeColors(this).css;
    const st = this.getState();
    const q = ARC.sample(st.s).q as Vec2;
    const waypoints = Array.from({ length: st.waypoints }, (_, i) => ARC.sample(i / (st.waypoints - 1)).q as Vec2);
    const track = Array.from({ length: 101 }, (_, i) => ARC.sample(i / 100).q as Vec2);

    // The timing: s(t) for all three, the selected one on top, and a cursor at the scrubbed time.
    const tEnd = Math.max(...Object.values(st.durations));
    const curve = (key: Timing) => {
      const n = Math.ceil(st.durations[key] / fixture.dt) + 1;
      const xs = Array.from({ length: n }, (_, i) => Math.min(i * fixture.dt, st.durations[key]));
      const ys = xs.map((t) => this.progress(t, key));
      return { xs, ys, color: color(key === st.timing ? "--w-accent" : "--ts-other"), width: key === st.timing ? 2.5 : 1.5 };
    };
    const frame = linePlot(this.timingPlot, {
      xRange: [0, tEnd], yRange: [0, 1], yStep: 0.5,   // ticks linePlot prints exactly (0.25 would read "0.3")
      defaultHeight: 210, defaultWidth: 320,
      pad: { l: 36, r: 8, t: 8, b: 22 }, font: "11px system-ui, sans-serif", xLabel: "t [s]", yLabel: "s",
      gridColor: color("--w-grid"), textColor: color("--w-muted"),
      series: [...TIMINGS.filter((x) => x.key !== st.timing).map((x) => curve(x.key)), curve(st.timing)],
    });
    if (frame) {
      strokePath(frame.ctx, [[frame.X(st.t), frame.Y(0)], [frame.X(st.t), frame.Y(1)]], color("--w-fg"), 1, [3, 3]);
      disk(frame.ctx, frame.X(st.t), frame.Y(st.s), 4, color("--w-accent"));
    }

    // The arm in its workspace: tool track, waypoints on it, the arm at q(s(t)).
    const g = hiDpi2d(this.arm, 210, 320);
    if (g) {
      const box = { x0: -0.4, x1: 2.0, y0: -0.25, y1: 1.95 };
      const k = Math.min(g.w / (box.x1 - box.x0), g.h / (box.y1 - box.y0));
      const px = ([x, y]: Vec2): Vec2 => [(g.w - k * (box.x1 - box.x0)) / 2 + (x - box.x0) * k,
        g.h - (g.h - k * (box.y1 - box.y0)) / 2 - (y - box.y0) * k];
      strokePath(g.ctx, track.map((p) => px(ARM.fk(p).ee)), color("--ts-other"), 2);
      for (const w of waypoints) disk(g.ctx, ...px(ARM.fk(w).ee), 2.5, color("--ts-wp"));
      const pose = ARM.fk(q);
      strokePath(g.ctx, [px(pose.base), px(pose.elbow), px(pose.ee)], color("--w-fg"), 5, [], true);
      disk(g.ctx, ...px(pose.ee), 5, color("--w-accent"));
    }

    // The same path in joint space, with the waypoints and the current point.
    const joint = linePlot(this.joint, {
      xRange: [0, 1.2], yRange: [0, 0.8], yStep: 0.2, defaultHeight: 210, defaultWidth: 320,
      pad: { l: 36, r: 8, t: 8, b: 22 }, font: "11px system-ui, sans-serif", xLabel: "q1", yLabel: "q2",
      gridColor: color("--w-grid"), textColor: color("--w-muted"),
      series: [{ xs: track.map((p) => p[0]), ys: track.map((p) => p[1]), color: color("--ts-other"), width: 2 }],
    });
    if (joint) {
      for (const w of waypoints) disk(joint.ctx, joint.X(w[0]), joint.Y(w[1]), 2.5, color("--ts-wp"));
      disk(joint.ctx, joint.X(q[0]), joint.Y(q[1]), 5, color("--w-accent"));
    }
  }
}

export const registerTrajectoryScrubber = define("trajectory-scrubber", TrajectoryScrubberElement);
