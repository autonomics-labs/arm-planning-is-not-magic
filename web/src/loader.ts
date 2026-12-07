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

/** Import (once) the widget for `tag`; the browser then upgrades every <tag> on the page. */
const loaded = new Map<string, Promise<void>>();
export function loadWidget(tag: string): Promise<void> {
  let done = loaded.get(tag);
  if (!done) {
    done = WIDGETS[tag]().catch((err) => console.error(`<${tag}> could not be loaded`, err));
    // Loaded: the widget draws over its fallback. Failed: show the fallback after all.
    done.then(() => document.querySelectorAll(tag).forEach((el) => el.removeAttribute(PENDING)));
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
  for (const el of elements) {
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
