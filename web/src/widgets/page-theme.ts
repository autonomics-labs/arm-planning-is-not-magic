/**
 * Small accessibility helpers shared by the widgets.
 *
 * - `followPageScheme(host)`: mirror the docs page's colour scheme onto the widget as a `data-dark` attribute,
 *   so the widget's CSS can say `:host([data-dark]) { ... }`. The shorter `:host-context([data-md-color-scheme=
 *   "slate"])` only works in Chromium: Safari and Firefox kept the widgets white on a dark page. Do not put
 *   `:host-context(...)` in the same selector list either, because a browser that doesn't know it drops the whole rule.
 * - `Announcer`: a polite screen-reader message that is spoken once things stop changing, instead of on every
 *   frame of a drag.
 * - `SR_ONLY_CSS`: the usual "visually hidden but read aloud" class (`.sr`).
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
 * Speaks into a polite live region, but only once the message has been stable for `delayMs` and only if it
 * differs from what was last spoken. A drag that changes the verdict 30 times a second becomes one announcement.
 */
export class Announcer {
  private timer: ReturnType<typeof setTimeout> | null = null;
  private lastSpoken = "";

  constructor(private readonly region: HTMLElement, private readonly delayMs = 500) {}

  /** Announce `message` after things settle. */
  say(message: string): void {
    this.cancel();
    this.timer = setTimeout(() => this.sayNow(message), this.delayMs);
  }

  /** Announce right away (for direct answers to a key press, e.g. "Obstacle 1 selected"). */
  sayNow(message: string): void {
    this.cancel();
    if (message === this.lastSpoken) return;
    this.lastSpoken = message;
    this.region.textContent = message;
  }

  /** Remember `message` as already known, without speaking it (e.g. the state shown when the page loads). */
  prime(message: string): void {
    this.lastSpoken = message;
  }

  cancel(): void {
    if (this.timer !== null) clearTimeout(this.timer);
    this.timer = null;
  }
}
