import { Announcer, RANGE_TARGET_CSS, SR_ONLY_CSS, followPageScheme } from "./page-theme";
import type { Ur5Scene } from "./ur5-scene";

/**
 * <ur5-viewer> — chapters 02/03 widget: the UR5 in 3D.
 *
 * Six sliders drive the arm (robots/ur5/ur5.urdf, the file Python's FK reads). With a target, the
 * widget also shows that pose as axes and, on request, every exact IK branch Python's URKinematics
 * found for it, as translucent ghosts: one tool pose, up to eight different arms. Click a branch to
 * move the arm onto it and watch the tool-to-target gap drop to zero.
 *
 * Embed: <ur5-viewer data-preset="chapter03">   (chapter02: sliders only; chapter03: IK branches)
 *          <img src="figures/03_ik_branches.png" alt="...">  (fallback, hidden once upgraded)
 *        </ur5-viewer>
 * data-target="<name>" picks another target from web/fixtures/ur5_ik.json (chapter03, wrist_singular, behind).
 * three.js is fetched only when a <ur5-viewer> connects (a separate chunk next to widgets.js).
 */

const PRESETS: Record<string, string | null> = { chapter02: null, chapter03: "chapter03" };
const START = [0, -1.2, 1.2, -1.2, -1.57, 0]; // rad: elbow up, tool pointing down, away from any target
const LABELS = ["q1 shoulder pan", "q2 shoulder lift", "q3 elbow", "q4 wrist 1", "q5 wrist 2", "q6 wrist 3"];

const STYLES = `
  :host { display: block; margin: 1.25rem 0; font-family: system-ui, -apple-system, "Segoe UI", Roboto, sans-serif;
    color: var(--ur-fg, #1e293b); --ur-bg: #f8fafc; --ur-border: #cbd5e1; --ur-muted: #475569; }
  :host([data-dark]) { --ur-fg: #e2e8f0; --ur-bg: #262a35; --ur-border: #3f4756; --ur-muted: #94a3b8; }
  .wrap { display: grid; grid-template-columns: minmax(0, 3fr) minmax(14rem, 2fr); gap: 0.75rem;
    background: var(--ur-bg); border: 1px solid var(--ur-border); border-radius: 8px; padding: 0.75rem; }
  :host { container-type: inline-size; } /* stack by the widget's own width (docs column), not the window's */
  @container (max-width: 760px) { .wrap { grid-template-columns: minmax(0, 1fr); } } /* 0 min: never wider than a phone */
  canvas { width: 100%; height: 22rem; display: block; border-radius: 6px; }
  input[type="range"] { min-width: 0; }
  ${RANGE_TARGET_CSS}
  ${SR_ONLY_CSS}
  .title { grid-column: 1 / -1; font-weight: 700; font-size: 0.98rem; } /* as in the other widgets */
  .prompt, .hint { grid-column: 1 / -1; margin: 0; font-size: 0.9rem; }
  .hint { color: var(--ur-muted); font-size: 0.8rem; }
  label { display: grid; grid-template-columns: 7.5rem minmax(0, 1fr) 3.5rem; align-items: center; gap: 0.4rem; font-size: 0.8rem; }
  /* On a phone the name column leaves the track too short: put the name and value above a full-width slider. */
  @container (max-width: 420px) {
    label { grid-template-columns: minmax(0, 1fr) 3.5rem; row-gap: 0; }
    label input { grid-column: 1 / -1; grid-row: 2; }
  }
  output { font-variant-numeric: tabular-nums; text-align: right; }
  .readout { margin: 0.6rem 0; font-variant-numeric: tabular-nums; font-size: 0.9rem; }
  .branches { display: flex; flex-wrap: wrap; gap: 0.3rem; }
  .branches[hidden] { display: none; }
  button { font: inherit; font-size: 0.8rem; padding: 0.25rem 0.55rem; border-radius: 4px; cursor: pointer;
    border: 1px solid var(--ur-border); background: transparent; color: inherit; }
  button.branch { border-left: 0.6rem solid var(--chip); }
  button:focus-visible, input:focus-visible, canvas:focus-visible { outline: 2px solid #0072b2; outline-offset: 2px; }
`;

const BaseElement: typeof HTMLElement =
  typeof HTMLElement !== "undefined" ? HTMLElement : (class {} as typeof HTMLElement);

export class Ur5ViewerElement extends BaseElement {
  private scene: Ur5Scene | null = null;
  // Bumped by every connect and disconnect. A mount still waiting for the 3D chunk compares its own number with
  // this one and stops if the element moved in the meantime (disconnect + connect in one task), so only the
  // latest mount builds a scene.
  private mountGen = 0;
  private stopFollowingScheme: (() => void) | null = null;

  connectedCallback(): void {
    if (!this.shadowRoot) this.attachShadow({ mode: "open" });
    this.stopFollowingScheme = followPageScheme(this); // sets data-dark; see page-theme.ts
    void this.mount(++this.mountGen);
  }

  disconnectedCallback(): void {
    this.stopFollowingScheme?.();
    this.mountGen++;
    this.scene?.dispose();
    this.scene = null;
  }

  private async mount(gen: number): Promise<void> {
    const root = this.shadowRoot!;
    let lazy: typeof import("./ur5-scene");
    try {
      lazy = await import("./ur5-scene");
    } catch {
      return this.showFallback(root, "The 3D view could not be loaded.");
    }
    if (gen !== this.mountGen) return;

    const preset = this.dataset.preset ?? "chapter03";
    const own = Object.prototype.hasOwnProperty.call(PRESETS, preset); // a preset named "toString" finds nothing
    const name = this.dataset.target ?? (own ? PRESETS[preset] : null) ?? null;
    const target = lazy.fixture.targets.find((t) => t.name === name) ?? null;
    const n = target?.solutions.length ?? 0;

    root.innerHTML = `<style>${STYLES}</style>
      <div class="wrap">
        <div class="title">${target ? "Inverse kinematics, live: one tool pose, several arms" : "Forward kinematics, live: six joint angles, one tool pose"}</div>
        ${target ? `<p class="prompt"><strong>Predict:</strong> how many different arms put the tool exactly on the axes? Then show the ghosts.</p>` : ""}
        <canvas tabindex="0" role="application" aria-roledescription="3D view"
          aria-label="UR5 arm in 3D. Arrow keys turn the view, plus and minus zoom, 0 resets it."></canvas>
        <div>
          ${LABELS.map((label) => `<label>${label}<input type="range" min="-3.1416" max="3.1416" step="0.01"><output aria-hidden="true"></output></label>`).join("")}
          <div class="readout"></div>
          <p class="sr" aria-live="polite"></p>
          ${target ? `<button class="toggle" aria-pressed="false">Show IK ghosts (${n})</button>
            <div class="branches" hidden>${target.solutions.map((_, i) => `<button class="branch" style="--chip:${lazy.BRANCH_COLORS[i % 8]}">Branch ${i + 1}</button>`).join("")}</div>` : ""}
        </div>
        <p class="hint">Drag or use the arrow keys to turn the view; Ctrl/⌘ + scroll or pinch to zoom. ${target ? "Every ghost's IK branch comes from the exact closed-form IK in core/kinematics/ur_kinematics.py." : "Joint 1 is at the base, joint 6 at the flange."}</p>
      </div>`;

    let scene: Ur5Scene;
    try {
      scene = lazy.createUr5Scene(root.querySelector("canvas")!, target?.pose ?? null, target?.solutions ?? []);
    } catch {
      return this.showFallback(root, "This browser has no WebGL, so here is the static figure.");
    }
    this.scene = scene;

    const sliders = [...root.querySelectorAll("input")];
    // Each <output> shows the angle; screen readers hear it from the slider's aria-valuetext instead, since an
    // <output> is a live region of its own and made every key press three announcements (#160).
    const outputs = [...root.querySelectorAll("output")];
    const readout = root.querySelector(".readout")!;
    // Screen readers hear the readout once the arm stops moving, not on every slider step, and not on load.
    const announcer = new Announcer(root.querySelector<HTMLElement>(".sr")!);
    // The exact joint angles. Sliders round to their step, so snapping to a branch writes q directly.
    let q = [...START];
    const pose = (next: readonly number[], announce = true) => {
      q = [...next];
      q.forEach((v, i) => {
        sliders[i].value = String(v);
        const degrees = Math.round((v * 180) / Math.PI) || 0; // `|| 0`: no "-0°"
        outputs[i].textContent = `${degrees}°`;
        sliders[i].setAttribute("aria-valuetext", `${degrees} degrees`);
      });
      readout.textContent = lazy.describe(scene.setArm(q), target?.pose ?? null);
      if (announce) announcer.say(readout.textContent);
      else announcer.prime(readout.textContent);
    };
    sliders.forEach((s, i) => s.addEventListener("input", () => pose(q.map((v, j) => (j === i ? Number(s.value) : v)))));

    const toggle = root.querySelector<HTMLButtonElement>(".toggle");
    const branches = root.querySelector<HTMLElement>(".branches");
    toggle?.addEventListener("click", () => {
      const on = toggle.getAttribute("aria-pressed") !== "true";
      toggle.setAttribute("aria-pressed", String(on));
      toggle.textContent = `${on ? "Hide" : "Show"} IK ghosts (${n})`;
      branches!.hidden = !on;
      scene.showGhosts(on);
    });
    root.querySelectorAll(".branch").forEach((b, i) => b.addEventListener("click", () => pose(target!.solutions[i])));

    pose(START, false);
  }

  private showFallback(root: ShadowRoot, message: string): void {
    root.innerHTML = `<p style="font-size:0.85rem;margin:0 0 0.5rem">${message}</p><slot></slot>`;
  }
}

export function registerUr5Viewer(): void {
  if (typeof customElements !== "undefined" && !customElements.get("ur5-viewer")) {
    customElements.define("ur5-viewer", Ur5ViewerElement);
  }
}
