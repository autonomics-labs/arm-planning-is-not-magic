/**
 * Theme and accessibility helpers shared by the widgets.
 *
 * - `followPageScheme(host)`: mirror the docs page's colour scheme onto the widget as a `data-dark` attribute,
 *   so the widget's CSS can say `:host([data-dark]) { ... }`. The shorter `:host-context([data-md-color-scheme=
 *   "slate"])` only works in Chromium: Safari and Firefox kept the widgets white on a dark page. Do not put
 *   `:host-context(...)` in the same selector list either, because a browser that doesn't know it drops the whole rule.
 * - `Announcer`: a polite screen-reader message that is spoken once things stop changing, instead of on every
 *   frame of a drag.
 * - `SR_ONLY_CSS`: the usual "visually hidden but read aloud" class (`.sr`).
 * - `WIDGET_PALETTE` / `WIDGET_CSS`: the shared `--w-*` colours (light and dark) and the two-plot card layout;
 *   `themeColors(host)` reads them back for the canvases, `sliderRow()` writes one labelled slider.
 */

/** True when the page is dark: Material's palette switch first, else the operating system's setting. */
export function pageIsDark(): boolean {
  if (typeof document === "undefined") return false;
  const scheme = document.body?.getAttribute("data-md-color-scheme");
  if (scheme) return scheme === "slate";
  return typeof matchMedia === "function" && matchMedia("(prefers-color-scheme: dark)").matches;
}

/**
 * Keep `host[data-dark]` in step with the page. `onChange` runs after each flip (canvases read their colours from
 * CSS variables, so they need a redraw). Returns a function that stops watching: call it in disconnectedCallback.
 */
export function followPageScheme(host: HTMLElement, onChange?: () => void): () => void {
  if (typeof document === "undefined") return () => {};
  const sync = () => {
    const dark = pageIsDark();
    if (host.hasAttribute("data-dark") === dark) return;
    host.toggleAttribute("data-dark", dark);
    onChange?.();
  };
  const observer = typeof MutationObserver === "undefined" ? null : new MutationObserver(sync);
  if (document.body) observer?.observe(document.body, { attributes: true, attributeFilter: ["data-md-color-scheme"] });
  const media = typeof matchMedia === "function" ? matchMedia("(prefers-color-scheme: dark)") : null;
  media?.addEventListener?.("change", sync);
  sync();
  return () => {
    observer?.disconnect();
    media?.removeEventListener?.("change", sync);
  };
}

/** True when the reader asked the operating system for less motion. */
export function prefersReducedMotion(): boolean {
  return typeof matchMedia === "function" && matchMedia("(prefers-reduced-motion: reduce)").matches;
}

/** Visually hidden, still read by screen readers. Put `<p class="sr" aria-live="polite"></p>` in the widget. */
export const SR_ONLY_CSS = `
  .sr { position: absolute; width: 1px; height: 1px; margin: -1px; padding: 0; overflow: hidden;
        clip-path: inset(50%); white-space: nowrap; border: 0; }
`;

/**
 * The colours every 2D widget shares, as `--w-*` variables on the host (Okabe–Ito on white, lighter tints on
 * Material's dark "slate"). Canvases read the same variables, so they follow dark mode too. A widget adds its own
 * colours after this block.
 */
export const WIDGET_PALETTE = `
  :host {
    display: block;
    margin: 1.25rem 0;
    font-family: system-ui, -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;
    color: var(--w-fg);
    --w-fg: #1e293b;
    --w-bg: #ffffff;
    --w-surface: #f8fafc;
    --w-border: #cbd5e1;
    --w-muted: #475569;
    --w-grid: rgba(100, 116, 139, 0.18);
    --w-accent: #0072b2;
    --w-safe: #0072b2;
    --w-hit: #d55e00;
    --w-ok: #009e73;
    --w-safe-text: #005f94;   /* badge text: >= 4.5:1 on its tinted background */
    --w-hit-text: #a54700;
    --w-ok-text: #006b4e;
  }
  /* Dark mode: data-dark is mirrored from the page by followPageScheme(); the host-context() selector is Chromium-only. */
  :host([data-dark]) {
    --w-fg: #e2e8f0;
    --w-bg: #1e2129;
    --w-surface: #262a35;
    --w-border: #3f4756;
    --w-muted: #94a3b8;
    --w-grid: rgba(148, 163, 184, 0.22);
    --w-accent: #38bdf8;
    --w-safe: #38bdf8;
    --w-hit: #fb923c;
    --w-ok: #34d399;
    --w-safe-text: #38bdf8;
    --w-hit-text: #fb923c;
    --w-ok-text: #34d399;
  }
`;

/** The shared `--w-*` colours as the widget computes them now (light or dark), plus `css(name)` for any other. */
export interface ThemeColors {
  fg: string; bg: string; muted: string; grid: string; accent: string; safe: string; hit: string; ok: string;
  /** The widget's C-obstacle fill (`--w-cobs`). */
  cobs: string;
  css(name: string): string;
}

/** Read the widget's colours for a canvas redraw. */
export function themeColors(host: Element): ThemeColors {
  const style = getComputedStyle(host);
  const css = (name: string) => style.getPropertyValue(name).trim();
  return {
    fg: css("--w-fg"), bg: css("--w-bg"), muted: css("--w-muted"), grid: css("--w-grid"), accent: css("--w-accent"),
    safe: css("--w-safe"), hit: css("--w-hit"), ok: css("--w-ok"), cobs: css("--w-cobs"), css,
  };
}

/** A labelled range input showing its value on the right (`<strong id="{id}-val">`); the input is `{id}-slider`. */
export function sliderRow(id: string, label: string, ariaLabel: string, min: string, max: string, step: string): string {
  return `<label class="slider-row">
            <span class="slider-top"><span>${label}</span><strong id="${id}-val"></strong></span>
            <input id="${id}-slider" type="range" min="${min}" max="${max}" step="${step}" aria-label="${ariaLabel}">
          </label>`;
}

/**
 * Palette plus the card layout of the two-plot widgets (cspace-twin, edge-tunnel, path-smoothing): header and
 * status badge (`.badge.safe` / `.hit` / `.ok`), two square plot panels, slider rows, buttons, focus rings, readout,
 * "Predict, then try" prompt, keyboard hint, touch and reduced-motion rules. Rules after it override.
 */
/** WCAG 2.5.8 target size for every slider: at least 24 CSS px tall (32 px on touch screens). Every widget with a
 *  range input includes this, so none can fall back to the browser's 16 px track (#93). */
export const RANGE_TARGET_CSS = `
  input[type="range"] { min-height: 24px; }
  @media (pointer: coarse) { input[type="range"] { min-height: 32px; } }
`;

export const WIDGET_CSS = `
  ${WIDGET_PALETTE}
  .card {
    background: var(--w-bg);
    border: 1px solid var(--w-border);
    border-radius: 10px;
    padding: 14px 16px;
    box-shadow: 0 2px 8px rgba(15, 23, 42, 0.06);
  }
  .header {
    display: flex;
    flex-wrap: wrap;
    justify-content: space-between;
    align-items: center;
    gap: 8px;
    margin-bottom: 10px;
  }
  .title {
    font-weight: 700;
    font-size: 0.98rem;
  }
  .badge {
    font-size: 0.78rem;
    font-weight: 700;
    padding: 3px 10px;
    border-radius: 999px;
    letter-spacing: 0.02em;
    border: 1.5px solid transparent;
  }
  .badge.safe {
    color: var(--w-safe-text);
    border-color: var(--w-safe);
    background: rgba(0, 114, 178, 0.12);
  }
  .badge.hit {
    color: var(--w-hit-text);
    border-color: var(--w-hit);
    background: rgba(213, 94, 0, 0.14);
  }
  .badge.ok {
    color: var(--w-ok-text);
    border-color: var(--w-ok);
    background: rgba(0, 158, 115, 0.12);
  }
  .panels {
    display: grid;
    grid-template-columns: repeat(auto-fit, minmax(260px, 1fr));
    gap: 12px;
  }
  .panel {
    position: relative;   /* anchors the touch "Editing" chip */
    background: var(--w-surface);
    border: 1px solid var(--w-border);
    border-radius: 8px;
    padding: 8px;
  }
  .panel-label {
    font-size: 0.78rem;
    font-weight: 600;
    color: var(--w-muted);
    margin-bottom: 6px;
    display: flex;
    justify-content: space-between;
    gap: 8px;
    flex-wrap: wrap;
  }
  .panel-label span {
    white-space: nowrap;
  }
  canvas {
    width: 100%;
    aspect-ratio: 1 / 1;
    display: block;
    border-radius: 6px;
    background: var(--w-bg);
    touch-action: none;
    cursor: crosshair;
  }
  .controls {
    display: grid;
    grid-template-columns: repeat(auto-fit, minmax(180px, 1fr));
    gap: 10px 14px;
    margin-top: 12px;
    align-items: center;
  }
  .slider-row {
    display: flex;
    flex-direction: column;
    gap: 3px;
    font-size: 0.82rem;
  }
  .slider-top {
    display: flex;
    justify-content: space-between;
    font-variant-numeric: tabular-nums;
  }
  input[type="range"] {
    width: 100%;
    accent-color: var(--w-accent);
    cursor: pointer;
  }
  ${RANGE_TARGET_CSS}
  /* Touch screens: vertical swipes over a plot scroll the page instead of trapping it, until the reader taps the
     plot (tapToEdit): then it takes every drag, with an outline and an "Editing" chip, until a tap elsewhere. */
  @media (pointer: coarse) {
    canvas { touch-action: pan-y; }
    canvas[data-editing] { touch-action: none; outline: 2px solid var(--w-accent); outline-offset: 2px; }
  }
  .edit-chip {
    position: absolute; left: 14px; top: 2.3em; z-index: 1; pointer-events: none;
    padding: 2px 8px; border-radius: 999px; font-size: 0.75rem; font-weight: 600;
    background: var(--w-accent); color: var(--w-bg);
  }
  .edit-chip[hidden] { display: none; }
  .actions {
    display: flex;
    flex-wrap: wrap;
    gap: 8px;
    align-items: center;
  }
  button, select {
    font: inherit;
    font-size: 0.82rem;
    font-weight: 600;
    padding: 6px 10px;
    border-radius: 6px;
    border: 1px solid var(--w-border);
    background: var(--w-surface);
    color: var(--w-fg);
    cursor: pointer;
  }
  button:hover, select:hover {
    border-color: var(--w-accent);
  }
  button:focus-visible,
  select:focus-visible,
  input[type="range"]:focus-visible,
  canvas:focus-visible {
    outline: 2px solid var(--w-accent);
    outline-offset: 2px;
  }
  .readout {
    margin-top: 10px;
    padding: 7px 10px;
    border-radius: 6px;
    background: var(--w-surface);
    border: 1px solid var(--w-border);
    font-size: 0.8rem;
    font-variant-numeric: tabular-nums;
    display: flex;
    flex-wrap: wrap;
    gap: 8px 16px;
    color: var(--w-muted);
  }
  .prompt {
    margin-top: 10px;
    padding: 8px 10px;
    border-left: 3px solid var(--w-accent);
    background: var(--w-surface);
    border-radius: 0 6px 6px 0;
    font-size: 0.82rem;
    line-height: 1.45;
  }
  .hint {
    margin: 8px 0 0;
    font-size: 0.78rem;
    color: var(--w-muted);
  }
  kbd {
    font: inherit;
    font-weight: 600;
    padding: 0 4px;
    border: 1px solid var(--w-border);
    border-radius: 4px;
  }
  ${SR_ONLY_CSS}
  @media (prefers-reduced-motion: reduce) {
    * { transition: none !important; animation: none !important; }
  }
  /* Once the two plots stack (the widget is narrower than 2 × 260 px plus gap, padding and border, as on a phone):
     the first plot, then the sliders and the readout, then the second plot, as in plotCardCss below. In page order
     the second plot and the keyboard hint came in between, 800 px apart on a 390 px screen (#158). Visual order
     only. A container query, not a media query: side by side, the plots keep page order at any screen width.
     "width < 566px", not "max-width: 565px": the grid stacks below exactly 566 px (2 × 260 + 12 + 2 × 16 + 2 × 1),
     and under browser zoom a widget can be 565.5 px wide, stacked but in page order with max-width. */
  :host { container-type: inline-size; }
  @container (width < 566px) {
    .card { display: flex; flex-direction: column; }
    .panels { display: contents; }
    .panel:first-child { order: 1; }
    .controls { order: 2; }
    .readout { order: 3; }
    .panel:not(:first-child) { order: 4; margin-top: 12px; }
    .hint { order: 5; }
    .prompt { order: 6; }
  }
`;

/**
 * Touch screens (coarse pointers): an interactive plot lets vertical swipes scroll the page (CSS touch-action: pan-y)
 * until the reader TAPS it. After that tap it takes every drag, vertical ones included (touch-action: none), shows an
 * outline and an "Editing · tap outside to scroll" chip, and keeps doing so until a tap anywhere else gives the page
 * its scrolling back. Without this, a vertical drag on a phone scrolled the page and moved the obstacle only part of
 * the way. Mouse, pen and keyboard are unaffected. Applies to every `canvas[role="application"]` in `root`; returns
 * a function that undoes it (call it when the widget leaves the page).
 */
export function tapToEdit(root: ShadowRoot): () => void {
  if (typeof matchMedia !== "function" || !matchMedia("(pointer: coarse)").matches) return () => {};
  const undo: (() => void)[] = [];
  for (const canvas of root.querySelectorAll<HTMLCanvasElement>('canvas[role="application"]')) {
    const chip = document.createElement("span");
    chip.className = "edit-chip";
    chip.setAttribute("role", "status");
    chip.hidden = true;
    chip.textContent = "Editing · tap outside to scroll";
    canvas.insertAdjacentElement("afterend", chip);
    const editing = (on: boolean) => {
      canvas.toggleAttribute("data-editing", on);
      chip.hidden = !on;
    };
    let start: [number, number] | null = null;
    const down = (e: PointerEvent) => { start = e.pointerType === "touch" ? [e.clientX, e.clientY] : null; };
    const up = (e: PointerEvent) => {
      if (start && Math.hypot(e.clientX - start[0], e.clientY - start[1]) < 10) editing(true);  // a tap, not a drag
      start = null;
    };
    const elsewhere = (e: Event) => {
      if (canvas.hasAttribute("data-editing") && !e.composedPath().includes(canvas)) editing(false);
    };
    canvas.addEventListener("pointerdown", down);
    canvas.addEventListener("pointerup", up);
    document.addEventListener("pointerdown", elsewhere, true);
    undo.push(() => {
      canvas.removeEventListener("pointerdown", down);
      canvas.removeEventListener("pointerup", up);
      document.removeEventListener("pointerdown", elsewhere, true);
      editing(false);
      chip.remove();
    });
  }
  return () => undo.forEach((f) => f());
}

/**
 * Speaks into a polite live region, but only once the message has been stable for `delayMs` and only if it
 * differs from what was last spoken. A drag that changes the verdict 30 times a second becomes one announcement.
 */
export class Announcer {
  private timer: ReturnType<typeof setTimeout> | null = null;
  private clearTimer: ReturnType<typeof setTimeout> | null = null;
  private lastSpoken = "";
  private lastKind: string | null = null;

  /**
   * `clearAfterMs` after speaking, the region is emptied (#160): a message left in it is read a second time by
   * anyone reading the widget line by line, next to the visible readout that says the same. Emptying a live region
   * isn't announced.
   */
  constructor(private readonly region: HTMLElement, private readonly delayMs = 500, private readonly clearAfterMs = 5000) {}

  /** Announce `message` after things settle. */
  say(message: string): void {
    this.cancelPending();
    this.timer = setTimeout(() => this.sayNow(message), this.delayMs);
  }

  /** Announce right away (for direct answers to a key press, e.g. "Obstacle 1 selected"). */
  sayNow(message: string): void {
    this.cancelPending();
    if (message === this.lastSpoken) return;
    this.lastSpoken = message;
    this.region.textContent = message;
    if (this.clearTimer !== null) clearTimeout(this.clearTimer);
    this.clearTimer = setTimeout(() => {
      this.region.textContent = "";
      this.clearTimer = null;
    }, this.clearAfterMs);
  }

  /** Remember `message` as already known, without speaking it (e.g. the state shown when the page loads). */
  prime(message: string): void {
    this.lastSpoken = message;
  }

  /**
   * For a verdict redrawn every frame: announce `message` (after things settle) only when its `kind` changes.
   * The first verdict, the state shown when the page loads, is only primed.
   */
  sayOnChange(kind: string, message: string): void {
    if (this.lastKind === null) this.prime(message);
    else if (kind !== this.lastKind) this.say(message);
    this.lastKind = kind;
  }

  /** Drop anything still to be said or cleared (the widget is going away). */
  cancel(): void {
    this.cancelPending();
    if (this.clearTimer !== null) clearTimeout(this.clearTimer);
    this.clearTimer = null;
  }

  private cancelPending(): void {
    if (this.timer !== null) clearTimeout(this.timer);
    this.timer = null;
  }
}

/**
 * Shared card, grid, legend, range-control, readout, prompt and phone-order CSS for multi-plot widgets.
 * `readoutFirst`: on phones, the readout goes between the primary plot and the controls, for a widget whose
 * controls are too tall to fit on one phone screen together with the plot and the readout (#158).
 */
export function plotCardCss(primaryPanel: string, canvasHeight: number, readoutFirst = false): string {
  return `
  .card { background: var(--w-bg); border: 1px solid var(--w-border); border-radius: 10px; padding: 14px 16px; }
  .title { font-weight: 700; font-size: 0.98rem; margin-bottom: 10px; }
  .panels { display: grid; grid-template-columns: repeat(auto-fit, minmax(240px, 1fr)); gap: 10px; }
  .panel { background: var(--w-surface); border: 1px solid var(--w-border); border-radius: 8px; padding: 6px; }
  .panel-title { margin: 2px 4px 4px; font-size: 0.8rem; font-weight: 600; color: var(--w-muted); }
  canvas { width: 100%; height: ${canvasHeight}px; display: block; }
  .legend { display: flex; flex-wrap: wrap; gap: 4px 14px; font-size: 0.78rem; color: var(--w-muted); margin: 0 4px 4px; }
  .key { display: inline-block; width: 18px; height: 3px; vertical-align: middle; margin-right: 4px; }
  .controls { display: grid; grid-template-columns: repeat(auto-fit, minmax(170px, 1fr)); gap: 10px 16px; margin-top: 12px; }
  label { display: flex; justify-content: space-between; gap: 8px; font-size: 0.85rem; }
  label b { font-variant-numeric: tabular-nums; white-space: nowrap; }
  input[type="range"] { width: 100%; accent-color: var(--w-accent); }
  input:focus-visible, button:focus-visible { outline: 2px solid var(--w-accent); outline-offset: 3px; }
  ${RANGE_TARGET_CSS}
  .readout { margin-top: 10px; padding: 8px 10px; border-radius: 8px; background: var(--w-surface);
             border: 1px solid var(--w-border); font-size: 0.86rem; line-height: 1.5; font-variant-numeric: tabular-nums; }
  .prompt { margin-top: 10px; padding: 8px 10px; border-left: 4px solid var(--w-accent);
            background: var(--w-surface); font-size: 0.86rem; }
  /* Phones: keep the controls and readout right under the primary plot (visual order only). */
  @media (max-width: 640px) {
    .card { display: flex; flex-direction: column; }
    .panels { display: contents; }
    .title { order: 0; }
    .panel.${primaryPanel} { order: 1; }
    .controls { order: ${readoutFirst ? 3 : 2}; }
    .readout { order: ${readoutFirst ? 2 : 3}; }
    .panel { order: 4; margin-top: 10px; }
    .prompt { order: 5; }
  }
  ${SR_ONLY_CSS}
`;
}
