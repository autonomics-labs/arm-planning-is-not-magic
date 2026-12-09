/**
 * The lifecycle the 2D widgets share (cspace-twin, edge-tunnel, path-smoothing, planner-stepper,
 * toppra-phase-plane): an open shadow root, dark mode that follows the page, at most one pending animation frame
 * (cancelled when the element leaves the page), and attribute changes applied only while connected.
 */
import type { Vec2 } from "../core/planar2link";
import { followPageScheme, tapToEdit } from "./page-theme";

// Node (vitest without jsdom, SSR) has no HTMLElement: the module must still load there.
const BaseElement: typeof HTMLElement =
  typeof HTMLElement !== "undefined" ? HTMLElement : (class {} as typeof HTMLElement);

export abstract class Widget extends BaseElement {
  protected readonly root: ShadowRoot = this.attachShadow({ mode: "open" });
  private stopTheme: () => void = () => {};
  private stopTapToEdit: () => void = () => {};
  private frameId: number | null = null;
  private frameDraw: (() => void) | null = null;

  /** Read the data-* attributes, recompute and redraw: on connect and on each attribute change while connected. */
  protected abstract refresh(): void;
  /** The page switched light/dark. Canvases read their colours from CSS, so they redraw. */
  protected abstract themeChanged(): void;
  /** Stop timers and playback when the element leaves the page. */
  protected stop(): void {}

  connectedCallback(): void {
    this.stopTheme = followPageScheme(this, () => this.themeChanged());
    this.stopTapToEdit = tapToEdit(this.root);  // touch screens: tap a plot to drag on it, tap elsewhere to scroll
    this.refresh();
    // Draw the first frame now, not on the next animation frame: the browser may paint the widget in between, and a
    // readout or slider value filled one frame late then pushed down whatever sits under it (on a phone, the second
    // plot: a layout shift of 0.19 on Linux Chromium, #158).
    this.drawPendingFrame();
  }

  disconnectedCallback(): void {
    this.stopTheme();
    this.stopTapToEdit();
    this.stop();     // first: stopping may redraw once (a paused player), and that frame is cancelled just below
    if (this.frameId !== null) cancelAnimationFrame(this.frameId);
    this.frameId = null;
    this.frameDraw = null;
  }

  attributeChangedCallback(): void {
    if (this.isConnected) this.refresh();
  }

  /** Attribute `name` as a finite number; null when it is missing or not a number. */
  protected numAttr(name: string): number | null {
    const value = Number(this.getAttribute(name));
    return this.hasAttribute(name) && Number.isFinite(value) ? value : null;
  }

  /** Attribute `name` as a pair "a, b" of finite numbers; null otherwise. */
  protected vecAttr(name: string): Vec2 | null {
    const parts = (this.getAttribute(name) || "").split(",").map((s) => Number(s.trim()));
    return parts.length === 2 && parts.every(Number.isFinite) ? [parts[0], parts[1]] : null;
  }

  /** Run `draw` on the next animation frame. Requests made before it runs share that frame. */
  protected requestFrame(draw: () => void): void {
    if (this.frameId !== null || typeof requestAnimationFrame === "undefined") return;
    this.frameDraw = draw;
    const id = requestAnimationFrame(() => {
      if (this.frameId !== id) return;   // drawn early by drawPendingFrame(), or cancelled
      this.frameId = null;
      this.runFrameDraw();
    });
    this.frameId = id;
  }

  /** Run the pending frame's draw now, if there is one; its animation frame then finds nothing to do. */
  private drawPendingFrame(): void {
    if (this.frameId === null) return;
    this.frameId = null;
    this.runFrameDraw();
  }

  private runFrameDraw(): void {
    const draw = this.frameDraw;
    this.frameDraw = null;
    draw?.();
  }
}

/**
 * `table[key]` if the table itself has that key, else undefined: a preset name from an attribute, such as "toString"
 * or "constructor", must not find a property every object inherits.
 */
export function ownEntry<T>(table: Record<string, T>, key: string | null | undefined): T | undefined {
  return key != null && Object.prototype.hasOwnProperty.call(table, key) ? table[key] : undefined; // not hasOwn: Safari 15.0-15.3
}

/** `registerX()` for a widget: define `<tag>` once, and only where custom elements exist. */
export function define(tag: string, element: CustomElementConstructor): () => void {
  return () => {
    if (typeof customElements !== "undefined" && !customElements.get(tag)) customElements.define(tag, element);
  };
}

const ARROWS: Record<string, Vec2> = { ArrowLeft: [-1, 0], ArrowRight: [1, 0], ArrowDown: [0, -1], ArrowUp: [0, 1] };

/**
 * The arrow keys move things on a plot (θ₁ or x left/right, θ₂ or y up/down): the [dx, dy] of one key press,
 * `step` long (Shift: `bigStep`), or null for any other key.
 */
export function arrowNudge(e: KeyboardEvent, step = 0.05, bigStep = 0.15): Vec2 | null {
  const dir = Object.prototype.hasOwnProperty.call(ARROWS, e.key) ? ARROWS[e.key] : null; // not hasOwn: Safari 15.0-15.3
  const s = e.shiftKey ? bigStep : step;
  return dir && [dir[0] * s, dir[1] * s];
}
