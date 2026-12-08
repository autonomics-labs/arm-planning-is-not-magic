import { Planar2LinkArm, type Vec2 } from "../core/planar2link";
import { UR5_ELBOW_PLANE, dlsJointVelocity, jacobian2, manipulability, velocityEllipse } from "../core/jacobian";
import { Announcer, RANGE_TARGET_CSS, SR_ONLY_CSS, themeColors, WIDGET_PALETTE } from "./page-theme";
import { define, Widget } from "./widget";

/**
 * <jacobian-ellipse> — chapter 02 widget: the Jacobian as a velocity ellipse, and what a singularity costs.
 *
 * Left: the UR5's elbow plane (upper arm + forearm as a planar 2-link arm, angles theta1 = -q2 and theta2 = -q3) with
 * the ellipse of tool velocities that unit joint speed can produce. Bend the elbow straight (theta2 -> 0) and the
 * ellipse flattens to a line: the tool can no longer move straight out from the base. Right: the joint speed needed for
 * 0.1 m/s in exactly that direction, by the plain inverse (blows up) and by Damped Least Squares (stays bounded, at the
 * price of not quite getting 0.1 m/s).
 *
 * Embed (after ch02's figure, which teaches something else, so the fallback is inline text, not that figure):
 *   <jacobian-ellipse data-q1="0.6" data-q2="1.2" data-lambda="0.05"><em>...</em></jacobian-ellipse>
 *
 * After arm-perf-2's prototype (.agent-coord/proposals/new-widgets.md), on the shared Widget base.
 */

const { l1: L1, l2: L2 } = UR5_ELBOW_PLANE;
const ARM = new Planar2LinkArm(L1, L2, []); // forward kinematics, written once (core/planar2link.ts)
const TOOL_SPEED = 0.1; // m/s, straight out from the base
const JOINT_SPEED_LIMIT = 3.15; // rad/s, the UR5's joint velocity limit in robots/ur5/ur5.urdf
const NEAR = 10; // condition number above which the pose counts as "near the elbow singularity"

const STYLES = `
  ${WIDGET_PALETTE}
  :host { --je-arm: #334155; --je-limit: #8a6100; }   /* --je-limit: 5.3:1 on the panel (WCAG 1.4.11) */
  :host([data-dark]) { --je-arm: #cbd5e1; --je-limit: #facc15; }
  .card { background: var(--w-bg); border: 1px solid var(--w-border); border-radius: 10px; padding: 14px 16px; }
  .title { font-weight: 700; font-size: 0.98rem; margin-bottom: 10px; }
  .panels { display: grid; grid-template-columns: repeat(auto-fit, minmax(240px, 1fr)); gap: 10px; }
  .panel { background: var(--w-surface); border: 1px solid var(--w-border); border-radius: 8px; padding: 6px; }
  .panel-title { margin: 2px 4px 4px; font-size: 0.8rem; font-weight: 600; color: var(--w-muted); }
  canvas { width: 100%; height: 230px; display: block; }
  .legend { display: flex; flex-wrap: wrap; gap: 4px 14px; font-size: 0.78rem; color: var(--w-muted); margin: 0 4px 4px; }
  .key { display: inline-block; width: 18px; height: 3px; vertical-align: middle; margin-right: 4px; }
  .controls { display: grid; grid-template-columns: repeat(auto-fit, minmax(170px, 1fr)); gap: 10px 16px; margin-top: 12px; }
  label { display: flex; justify-content: space-between; font-size: 0.85rem; }
  label b { font-variant-numeric: tabular-nums; }
  input[type="range"] { width: 100%; accent-color: var(--w-accent); }
  input[type="range"]:focus-visible { outline: 2px solid var(--w-accent); outline-offset: 3px; }
  ${RANGE_TARGET_CSS}
  .readout { margin-top: 10px; padding: 8px 10px; border-radius: 8px; background: var(--w-surface);
             border: 1px solid var(--w-border); font-size: 0.86rem; line-height: 1.5; font-variant-numeric: tabular-nums; }
  .near { color: var(--w-hit-text); font-weight: 600; }
  .prompt { margin-top: 10px; padding: 8px 10px; border-left: 4px solid var(--w-accent); background: var(--w-surface);
            font-size: 0.86rem; }
  /* Phones: keep the sliders and the readout right under the arm they change (visual order only). */
  @media (max-width: 640px) {
    .card { display: flex; flex-direction: column; }
    .panels { display: contents; }
    .title { order: 0; }
    .panel.arm { order: 1; }
    .controls { order: 2; }
    .readout { order: 3; }
    .panel { order: 4; margin-top: 10px; }
    .prompt { order: 5; }
  }
  ${SR_ONLY_CSS}
`;

const SLIDERS = [
  { key: "q1", label: "Shoulder θ₁", unit: "rad", min: -3.14, max: 3.14, step: 0.01 },
  { key: "q2", label: "Elbow θ₂", unit: "rad", min: -3.14, max: 3.14, step: 0.01 },
  { key: "lambda", label: "Damping λ", unit: "m", min: 0, max: 0.2, step: 0.005 },
] as const;
type Key = (typeof SLIDERS)[number]["key"];

export interface JacobianState {
  q1: number;
  q2: number;
  lambda: number;
  s1: number;
  s2: number;
  w: number;
  condition: number;
  plainSpeed: number;
  dlsSpeed: number;
  /** Fraction of the asked tool speed that the damped joint velocity actually produces, |J qd_dls| / |v|. */
  dlsToolFraction: number;
  near: boolean;
}

/** Everything the widget shows for one pose. Pure, so tests can check it without a canvas. */
export function analyse(q1: number, q2: number, lambda: number): JacobianState {
  const J = jacobian2(L1, L2, q1, q2);
  const { s1, s2 } = velocityEllipse(J);
  const out = radialSpeed(q1, q2);
  const plain = dlsJointVelocity(J, out, 0);
  const dls = dlsJointVelocity(J, out, lambda);
  const achieved = Math.hypot(J[0][0] * dls[0] + J[0][1] * dls[1], J[1][0] * dls[0] + J[1][1] * dls[1]);
  return {
    q1, q2, lambda, s1, s2, w: manipulability(J), condition: s2 > 0 ? s1 / s2 : Infinity,
    plainSpeed: Math.hypot(...plain), dlsSpeed: Math.hypot(...dls), dlsToolFraction: achieved / TOOL_SPEED,
    near: s2 === 0 || s1 / s2 > NEAR,
  };
}

/** 0.1 m/s straight out from the base: the direction the arm loses when the elbow is straight or folded. */
function radialSpeed(q1: number, q2: number): Vec2 {
  const [x, y] = ARM.fk([q1, q2]).ee;
  const r = Math.hypot(x, y) || 1;
  return [(TOOL_SPEED * x) / r, (TOOL_SPEED * y) / r];
}

export class JacobianEllipseElement extends Widget {
  static observedAttributes = ["data-q1", "data-q2", "data-lambda"];

  private values: Record<Key, number> = { q1: 0.6, q2: 1.2, lambda: 0.05 };
  private sliders = {} as Record<Key, HTMLInputElement>;
  private shown = {} as Record<Key, HTMLElement>;
  private arm!: HTMLCanvasElement;
  private chart!: HTMLCanvasElement;
  private readout!: HTMLElement;
  private announcer!: Announcer;
  private state!: JacobianState;

  constructor() {
    super();
    this.buildDom();
  }

  protected refresh(): void {
    for (const { key, min, max } of SLIDERS) {
      const value = this.numAttr(`data-${key}`);
      if (value !== null) this.values[key] = Math.min(max, Math.max(min, value));
    }
    this.update();
  }

  protected themeChanged(): void {
    this.requestFrame(() => this.draw()); // the canvases read CSS colours
  }

  protected stop(): void {
    this.announcer.cancel();
  }

  /** The numbers on screen, for tests and debugging. */
  getState(): JacobianState {
    return { ...this.state };
  }

  private buildDom(): void {
    const slider = ({ key, label, unit, min, max, step }: (typeof SLIDERS)[number]) => `
      <div><label for="${key}-slider"><span>${label}</span><b id="${key}-value"></b></label>
      <input id="${key}-slider" type="range" min="${min}" max="${max}" step="${step}" aria-label="${label} in ${unit}"></div>`;
    this.root.innerHTML = `
      <style>${STYLES}</style>
      <div class="card" role="region" aria-label="Jacobian velocity ellipse and the elbow singularity">
        <div class="title">The Jacobian as a velocity ellipse: what the elbow singularity costs</div>
        <div class="panels">
          <div class="panel arm">
            <p class="panel-title">UR5 elbow plane: tool velocities from unit joint speed</p>
            <canvas id="arm" role="img" aria-label="Upper arm and forearm with the velocity ellipse at the tool"></canvas>
          </div>
          <div class="panel">
            <p class="panel-title">Joint speed for ${TOOL_SPEED} m/s straight out, against elbow angle</p>
            <div class="legend">
              <span><span class="key" style="background:var(--w-hit)"></span>plain inverse J⁻¹</span>
              <span><span class="key" style="background:var(--w-ok)"></span>damped least squares</span>
              <span><span class="key" style="background:var(--je-limit)"></span>UR5 joint limit</span>
            </div>
            <canvas id="chart" role="img" aria-label="Joint speed needed by the plain inverse and by damped least squares as the elbow angle varies"></canvas>
          </div>
        </div>
        <div class="controls">${SLIDERS.map(slider).join("")}</div>
        <div class="readout" id="readout"></div>
        <p class="sr" id="announce" role="status" aria-live="polite"></p>
        <div class="prompt"><b>Predict, then try:</b> slide the elbow θ₂ toward 0. Which way does the ellipse flatten first,
          and why does the plain inverse need more joint speed than the UR5 has? Then raise λ: what does damping give up?</div>
      </div>`;
    for (const { key } of SLIDERS) {
      this.sliders[key] = this.root.getElementById(`${key}-slider`) as HTMLInputElement;
      this.shown[key] = this.root.getElementById(`${key}-value`) as HTMLElement;
      this.sliders[key].addEventListener("input", () => {
        this.values[key] = Number(this.sliders[key].value);
        this.update();
        if (key === "lambda") this.announcer.say(dampingMessage(this.state));
      });
    }
    this.arm = this.root.getElementById("arm") as HTMLCanvasElement;
    this.chart = this.root.getElementById("chart") as HTMLCanvasElement;
    this.readout = this.root.getElementById("readout") as HTMLElement;
    this.announcer = new Announcer(this.root.getElementById("announce") as HTMLElement);
  }

  private update(): void {
    this.state = analyse(this.values.q1, this.values.q2, this.values.lambda);
    for (const { key } of SLIDERS) {
      this.sliders[key].value = String(this.values[key]);
      this.shown[key].textContent = this.values[key].toFixed(key === "lambda" ? 3 : 2);
    }
    // a screen reader speaks the value with its unit, not a bare number
    for (const { key, unit } of SLIDERS) {
      const name = { q1: "shoulder angle", q2: "elbow angle", lambda: "damping" }[key];
      const words = { rad: "radians", m: "metres" }[unit];
      this.sliders[key].setAttribute("aria-valuetext", `${name} ${this.values[key].toFixed(key === "lambda" ? 3 : 2)} ${words}`);
    }
    const s = this.state;
    this.readout.innerHTML = `
      σ₁ ${s.s1.toFixed(3)} · σ₂ ${s.s2.toFixed(3)} m/s per rad/s · manipulability w ${s.w.toFixed(4)} ·
      condition ${Number.isFinite(s.condition) ? s.condition.toFixed(1) : "∞"}
      ${s.near ? '<span class="near">· near the elbow singularity</span>' : ""}<br>
      For ${TOOL_SPEED} m/s straight out: plain inverse ${fmt(s.plainSpeed)} rad/s, damped ${fmt(s.dlsSpeed)} rad/s
      (damping trades accuracy for bounded speed${s.near ? `; here the tool moves at ${(100 * s.dlsToolFraction).toFixed(0)} % of the asked speed` : ""}).`;
    // Spoken only when the pose enters or leaves the near-singular zone, after the slider settles.
    this.announcer.sayOnChange(
      s.near ? "near" : "far",
      s.near ? `Near the elbow singularity: smallest axis ${s.s2.toFixed(3)}` : "Away from the singularity",
    );
    this.requestFrame(() => this.draw());
  }

  private draw(): void {
    const color = themeColors(this).css;
    this.drawArm(color);
    this.drawChart(color);
  }

  private drawArm(color: (name: string) => string): void {
    const g = sized(this.arm);
    if (!g) return;
    const { ctx, w, h } = g;
    const scale = Math.min(w, h) / (2 * (L1 + L2) + 0.25);
    const px = (x: number, y: number): [number, number] => [w / 2 + x * scale, h / 2 - y * scale];
    const { q1, q2 } = this.values;
    const { elbow, ee: tool } = ARM.fk([q1, q2]);
    ctx.strokeStyle = color("--w-grid");
    ctx.lineWidth = 1;
    for (const r of [L1 + L2, Math.abs(L1 - L2)]) {
      ctx.beginPath();
      ctx.arc(w / 2, h / 2, r * scale, 0, 2 * Math.PI);
      ctx.stroke();
    }
    ctx.strokeStyle = color("--je-arm");
    ctx.lineWidth = 5;
    ctx.lineCap = "round";
    ctx.beginPath();
    ctx.moveTo(...px(0, 0));
    ctx.lineTo(...px(elbow[0], elbow[1]));
    ctx.lineTo(...px(tool[0], tool[1]));
    ctx.stroke();
    ctx.fillStyle = color("--je-arm");
    for (const [x, y] of [[0, 0], elbow]) {
      ctx.beginPath();
      ctx.arc(...px(x, y), 5, 0, 2 * Math.PI);
      ctx.fill();
    }
    // The ellipse of tool velocities, drawn at 0.6 m on screen per 1 m/s.
    const { s1, s2, angle } = velocityEllipse(jacobian2(L1, L2, q1, q2));
    const k = 0.6 * scale;
    const [cx, cy] = px(tool[0], tool[1]);
    ctx.strokeStyle = color("--w-accent");
    ctx.fillStyle = color("--w-accent");
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.ellipse(cx, cy, Math.max(s1 * k, 0.5), Math.max(s2 * k, 0.5), -angle, 0, 2 * Math.PI);
    ctx.globalAlpha = 0.15;
    ctx.fill();
    ctx.globalAlpha = 1;
    ctx.stroke();
  }

  private drawChart(color: (name: string) => string): void {
    const g = sized(this.chart);
    if (!g) return;
    const { ctx, w, h } = g;
    const yMax = 5; // rad/s shown; the plain inverse goes to infinity at q2 = 0 and ±π
    const pad = { l: 34, r: 8, t: 8, b: 22 };
    const X = (q2: number) => pad.l + ((q2 + Math.PI) / (2 * Math.PI)) * (w - pad.l - pad.r);
    const Y = (v: number) => h - pad.b - (Math.min(v, yMax) / yMax) * (h - pad.t - pad.b);
    ctx.fillStyle = color("--w-muted");
    ctx.font = "11px system-ui, sans-serif";
    for (const v of [0, 1, 2, 3, 4, 5]) ctx.fillText(String(v), 8, Y(v) + 4);
    for (const [q, t] of [[-Math.PI, "−π"], [0, "0"], [Math.PI, "π"]] as const) ctx.fillText(t, X(q) - 6, h - 6);
    ctx.strokeStyle = color("--je-limit");
    ctx.setLineDash([5, 4]);
    ctx.beginPath();
    ctx.moveTo(X(-Math.PI), Y(JOINT_SPEED_LIMIT));
    ctx.lineTo(X(Math.PI), Y(JOINT_SPEED_LIMIT));
    ctx.stroke();
    ctx.setLineDash([]);
    for (const [lambda, name] of [[0, "--w-hit"], [this.values.lambda, "--w-ok"]] as const) {
      ctx.strokeStyle = color(name);
      ctx.lineWidth = 2;
      ctx.beginPath();
      for (let i = 0; i <= 400; i++) {
        const q2 = -Math.PI + (2 * Math.PI * i) / 400;
        const speed = Math.hypot(...dlsJointVelocity(jacobian2(L1, L2, this.values.q1, q2), radialSpeed(this.values.q1, q2), lambda));
        const y = Y(Number.isFinite(speed) ? speed : yMax);
        if (i === 0) ctx.moveTo(X(q2), y);
        else ctx.lineTo(X(q2), y);
      }
      ctx.stroke();
    }
    ctx.strokeStyle = color("--w-fg");
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(X(this.values.q2), pad.t);
    ctx.lineTo(X(this.values.q2), h - pad.b);
    ctx.stroke();
  }
}

/** What raising λ gives up, in words (the prompt's last question), spoken once the slider settles (#160). */
export function dampingMessage(s: JacobianState): string {
  const head = `Damping ${s.lambda.toFixed(3)} metres: for ${TOOL_SPEED} m/s straight out, the joints need ${fmt(s.dlsSpeed)} rad/s`;
  return s.near
    ? `${head}, and the tool moves at ${(100 * s.dlsToolFraction).toFixed(0)} % of the asked speed.`
    : `${head}; the plain inverse needs ${fmt(s.plainSpeed)} rad/s.`;
}

function fmt(v: number): string {
  return Number.isFinite(v) ? (v > 99 ? ">99" : v.toFixed(2)) : "∞";
}

function sized(canvas: HTMLCanvasElement): { ctx: CanvasRenderingContext2D; w: number; h: number } | null {
  const ctx = canvas.getContext("2d");
  if (!ctx) return null;
  const dpr = typeof window !== "undefined" ? Math.min(window.devicePixelRatio || 1, 2) : 1;
  const w = canvas.clientWidth || 320, h = canvas.clientHeight || 230;
  canvas.width = Math.round(w * dpr);
  canvas.height = Math.round(h * dpr);
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, w, h);
  return { ctx, w, h };
}

export const registerJacobianEllipse = define("jacobian-ellipse", JacobianEllipseElement);
