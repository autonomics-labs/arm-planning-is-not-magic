/**
 * Entry module of `web/dist/widgets.js`, the one script every docs page loads.
 *
 * It is a few hundred bytes on purpose. Each widget's code is a separate chunk next to it, imported only when
 * one of its elements is on the page and within a couple of screens of the viewport; until then the element
 * shows its static fallback (the figure inside it). A page without widgets downloads nothing else, and only a
 * page with <ur5-viewer> ever fetches three.js and the UR5 meshes.
 *
 * `src/widgets.ts` is the eager "everything" module (all classes, all registered at once): the vitest suites
 * and the dev playground (index.html) use it. A new widget goes in both lists.
 */

import { HEIGHTS, WIDTHS } from "./widget-heights";

const WIDGETS: Record<string, () => Promise<void>> = {
  "cspace-twin": async () => (await import("./widgets/cspace-twin")).registerCSpaceTwin(),
  "planner-stepper": async () => (await import("./widgets/planner-stepper")).registerPlannerStepper(),
  "edge-tunnel": async () => (await import("./widgets/edge-tunnel")).registerEdgeTunnel(),
  "path-smoothing": async () => (await import("./widgets/path-smoothing")).registerPathSmoothing(),
  "toppra-phase-plane": async () => (await import("./widgets/toppra-phase-plane")).registerToppraPhasePlane(),
  "ur5-viewer": async () => (await import("./widgets/ur5-viewer")).registerUr5Viewer(),
  "jacobian-ellipse": async () => (await import("./widgets/jacobian-ellipse")).registerJacobianEllipse(),
  "tracking-controller": async () => (await import("./widgets/tracking-controller")).registerTrackingController(),
  "trajectory-scrubber": async () => (await import("./widgets/trajectory-scrubber")).registerTrajectoryScrubber(),
  "ruckig-vs-toppra": async () => (await import("./widgets/ruckig-vs-toppra")).registerRuckigVsToppra(),
};

/**
 * How far below (or above) the viewport a widget starts loading. Generous, so the widget is usually live
 * before the reader gets there, and before the browser fetches the lazy fallback image it replaces.
 */
const LOAD_AHEAD = "2500px 0px";

/**
 * While the code of a widget below the fold is on its way, its fallback figure stays hidden and a placeholder
 * keeps its place. The docs mark those figures loading="lazy", and a hidden lazy image is never fetched: a
 * reader with JavaScript doesn't download a figure the widget would cover. A widget already on screen keeps
 * its figure until it is live (the browser fetched it before this script ran, and hiding it would make the
 * page jump). Without JavaScript nothing here runs and every figure shows.
 */
const PENDING = "data-widget-pending";
const PENDING_CSS = `[${PENDING}] { display: block; min-height: 24rem; } [${PENDING}] > img { display: none; }`;

/**
 * The height `el` will have once it is live, at this screen width: measured (web/src/widget-heights.ts, from
 * tools/widget_heights.py) and interpolated between the measured widths. Null for a widget not in the table.
 * Reserving it keeps the page still when the widget goes live: on a phone a widget is 1,000-2,000 px tall, and a
 * reader who follows a link to a section reaches it before its code arrives (layout shift up to 1.7 on ch02).
 */
export function reservedHeight(el: Element, width: number): number | null {
  const preset = el.getAttribute("data-preset");
  const key = Object.keys(HEIGHTS).find((k) => k === `${el.localName} ${preset}`)
    ?? Object.keys(HEIGHTS).find((k) => k === el.localName)
    ?? Object.keys(HEIGHTS).find((k) => k.startsWith(`${el.localName} `));
  if (!key) return null;
  const heights = HEIGHTS[key];
  if (width <= WIDTHS[0]) return heights[0];
  for (let i = 1; i < WIDTHS.length; i++) {
    if (width <= WIDTHS[i]) {
      const f = (width - WIDTHS[i - 1]) / (WIDTHS[i] - WIDTHS[i - 1]);
      return Math.round(heights[i - 1] + f * (heights[i] - heights[i - 1]));
    }
  }
  return heights[heights.length - 1];
}

/**
 * Each widget's own min-height and display, put back once it has drawn (or its code failed and the figure shows after
 * all). The reserved box is a block: a custom element is inline by default, and min-height does nothing to an inline
 * box (a defined <ur5-viewer> was 0 px tall, its reservation ignored, until its 3D scene arrived).
 */
const ownStyle = new WeakMap<HTMLElement, [string, string]>();
export function reserve(el: HTMLElement, height: number): void {
  ownStyle.set(el, [el.style.minHeight, el.style.display]);
  el.style.minHeight = `${height}px`;
  el.style.display = "block";
}
function release(el: HTMLElement): void {
  const own = ownStyle.get(el);
  if (!own) return;
  [el.style.minHeight, el.style.display] = own;
  ownStyle.delete(el);
}

/** How tall a live widget's own content is (its shadow root's boxes), whatever height is reserved around it. */
function drawnHeight(el: HTMLElement): number {
  const top = el.getBoundingClientRect().top;
  let bottom = top;
  for (const child of el.shadowRoot?.children ?? []) bottom = Math.max(bottom, child.getBoundingClientRect().bottom);
  return bottom - top;
}

/**
 * Release the reserved height once the widget has drawn most of itself. Being defined isn't enough: <ur5-viewer>
 * is 0 px tall for seconds after that, until three.js and the meshes arrive. Failed, or still not drawn after
 * RELEASE_AFTER_MS: release anyway, so a widget never keeps a stale gap.
 */
const RELEASE_AFTER_MS = 20000;
export function releaseWhenDrawn(el: HTMLElement): void {
  if (!ownStyle.has(el)) return;
  const reserved = parseFloat(el.style.minHeight) || 0;
  const started = Date.now();
  const check = () => {
    if (!el.shadowRoot || drawnHeight(el) >= reserved / 2 || Date.now() - started > RELEASE_AFTER_MS) release(el);
    else setTimeout(check, 200);
  };
  check();
}

/** Import (once) the widget for `tag`; the browser then upgrades every <tag> on the page. */
const loaded = new Map<string, Promise<void>>();
export function loadWidget(tag: string): Promise<void> {
  let done = loaded.get(tag);
  if (!done) {
    done = WIDGETS[tag]().catch((err) => console.error(`<${tag}> could not be loaded`, err));
    // Loaded: the widget draws over its fallback. Failed: show the fallback after all.
    done.then(() => document.querySelectorAll<HTMLElement>(tag).forEach((el) => {
      el.removeAttribute(PENDING);
      releaseWhenDrawn(el);   // live and drawn in the space kept for it, or failed: its figure shows as usual
    }));
    loaded.set(tag, done);
  }
  return done;
}

/** Start watching every widget element in `root`. Returns the observer (null if none is needed). */
export function loadWidgetsNearViewport(root: ParentNode = document): IntersectionObserver | null {
  const elements = Object.keys(WIDGETS).flatMap((tag) => [...root.querySelectorAll(tag)]);
  if (elements.length === 0) return null;
  // Read every position before changing any placeholder's size. Interleaving those reads with DOM writes
  // forces the browser to lay out a long, maths-heavy chapter again for each widget.
  const belowFold = new Set(elements.filter((el) => el.getBoundingClientRect().top > innerHeight));
  if (!document.getElementById("widget-pending-css")) {
    const style = document.head.appendChild(document.createElement("style"));
    style.id = "widget-pending-css";
    style.textContent = PENDING_CSS;
  }
  for (const el of elements as HTMLElement[]) {
    const height = reservedHeight(el, innerWidth);
    if (height !== null && !customElements.get(el.localName)) reserve(el, height);
    if (belowFold.has(el)) el.setAttribute(PENDING, "");
    else void loadWidget(el.localName); // on screen already: don't wait for the observer's first callback
  }
  if (typeof IntersectionObserver === "undefined") {
    elements.forEach((el) => void loadWidget(el.localName));
    return null;
  }
  const observer = new IntersectionObserver(
    (entries) => {
      for (const entry of entries) {
        if (!entry.isIntersecting) continue;
        observer.unobserve(entry.target);
        void loadWidget(entry.target.localName);
      }
    },
    { rootMargin: LOAD_AHEAD },
  );
  elements.forEach((el) => observer.observe(el));
  return observer;
}

if (typeof document !== "undefined") loadWidgetsNearViewport();
