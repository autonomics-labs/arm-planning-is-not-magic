// @vitest-environment jsdom
// The site's entry (dist/widgets.js = src/loader.ts) loads a widget's code only when one of its elements is near
// the viewport, so a page pays only for the widgets its reader scrolls to.
import { afterEach, describe, expect, it, vi } from "vitest";

/** A stand-in IntersectionObserver whose callback the test fires by hand. */
class FakeObserver {
  static last: FakeObserver;
  readonly watched = new Set<Element>();
  constructor(readonly callback: IntersectionObserverCallback, readonly options?: IntersectionObserverInit) {
    FakeObserver.last = this;
  }
  observe(el: Element) { this.watched.add(el); }
  unobserve(el: Element) { this.watched.delete(el); }
  disconnect() { this.watched.clear(); }
  /** Pretend `el` scrolled near the viewport. */
  reveal(el: Element) {
    this.callback([{ target: el, isIntersecting: true } as unknown as IntersectionObserverEntry], this as never);
  }
}

afterEach(() => {
  document.body.innerHTML = "";
  vi.unstubAllGlobals();
  vi.restoreAllMocks();
  vi.resetModules();
});

describe("lazy widget loader", () => {
  it("reads all widget positions before changing placeholder sizes", async () => {
    vi.stubGlobal("IntersectionObserver", FakeObserver);
    const { loadWidgetsNearViewport } = await import("../loader");
    document.body.innerHTML = `<ur5-viewer></ur5-viewer><jacobian-ellipse></jacobian-ellipse>`;
    const positions = vi.spyOn(Element.prototype, "getBoundingClientRect").mockImplementation(() => {
      expect(document.querySelector("[data-widget-pending]")).toBeNull();
      return { top: 5000 } as DOMRect;
    });
    loadWidgetsNearViewport();
    expect(positions).toHaveBeenCalledTimes(2);
    expect(document.querySelectorAll("[data-widget-pending]")).toHaveLength(2);
  });

  it("watches only widget elements and loads a widget when it comes near the viewport", async () => {
    vi.stubGlobal("IntersectionObserver", FakeObserver);
    // Both widgets sit below the first screen (jsdom has no layout, so say where they are).
    vi.spyOn(Element.prototype, "getBoundingClientRect").mockReturnValue({ top: 5000 } as DOMRect);
    document.body.innerHTML = `<p>text</p><edge-tunnel></edge-tunnel><toppra-phase-plane></toppra-phase-plane>`;
    const { loadWidget } = await import("../loader");
    const observer = FakeObserver.last;
    expect(observer.options?.rootMargin).toMatch(/px/);
    expect([...observer.watched].map((el) => el.localName).sort()).toEqual(["edge-tunnel", "toppra-phase-plane"]);
    expect(customElements.get("edge-tunnel")).toBeUndefined();
    // Until its code arrives, a widget hides its fallback figure (so a lazy one is never fetched).
    const pending = () => [...document.querySelectorAll("[data-widget-pending]")].map((el) => el.localName);
    expect(pending()).toEqual(["edge-tunnel", "toppra-phase-plane"]);

    const tunnel = document.querySelector("edge-tunnel")!;
    observer.reveal(tunnel);
    await loadWidget("edge-tunnel"); // the same promise the observer started
    expect(customElements.get("edge-tunnel")).toBeDefined();
    expect(observer.watched.has(tunnel)).toBe(false);
    expect(pending()).toEqual(["toppra-phase-plane"]);
    expect(customElements.get("toppra-phase-plane")).toBeUndefined(); // still off-screen, still not loaded
  });

  it("loads everything on the page at once when IntersectionObserver is missing", async () => {
    vi.stubGlobal("IntersectionObserver", undefined);
    document.body.innerHTML = `<path-smoothing></path-smoothing>`;
    const { loadWidget, loadWidgetsNearViewport } = await import("../loader");
    expect(loadWidgetsNearViewport()).toBeNull();
    await loadWidget("path-smoothing");
    expect(customElements.get("path-smoothing")).toBeDefined();
  });
});

describe("reserved widget heights (persona pre-flight F4: the page doesn't jump when a widget goes live)", () => {
  it("interpolates the measured height for the screen width, by preset, and knows nothing else", async () => {
    const { reservedHeight } = await import("../loader");
    const { HEIGHTS, WIDTHS } = await import("../widget-heights");
    const el = document.createElement("toppra-phase-plane");
    el.dataset.preset = "appendixA2";
    const a2 = HEIGHTS["toppra-phase-plane appendixA2"];
    expect(reservedHeight(el, WIDTHS[2])).toBe(a2[2]);                                       // a measured width
    expect(reservedHeight(el, (WIDTHS[1] + WIDTHS[2]) / 2)).toBe(Math.round((a2[1] + a2[2]) / 2));   // between two
    expect(reservedHeight(el, 200)).toBe(a2[0]);                                           // narrower than measured
    expect(reservedHeight(el, 3000)).toBe(a2[a2.length - 1]);
    el.dataset.preset = "chapter08";
    expect(reservedHeight(el, WIDTHS[2])).toBe(HEIGHTS["toppra-phase-plane chapter08"][2]);
    expect(reservedHeight(document.createElement("not-a-widget"), 400)).toBeNull();
  });

  it("reserves a block of that height, and lets go only once the widget has drawn (not when it is defined)", async () => {
    vi.useFakeTimers();
    const { reserve, releaseWhenDrawn } = await import("../loader");
    document.body.innerHTML = `<x-viewer style="min-height: 5px"></x-viewer>`;
    const el = document.querySelector("x-viewer") as HTMLElement;
    reserve(el, 1200);
    expect([el.style.minHeight, el.style.display]).toEqual(["1200px", "block"]);   // a block: inline boxes ignore it
    const root = el.attachShadow({ mode: "open" });
    const card = root.appendChild(document.createElement("div"));
    let drawn = 0;                        // a defined widget whose 3D scene is still on its way: 0 px tall
    vi.spyOn(card, "getBoundingClientRect").mockImplementation(() => ({ bottom: drawn } as DOMRect));
    vi.spyOn(el, "getBoundingClientRect").mockImplementation(() => ({ top: 0 } as DOMRect));
    releaseWhenDrawn(el);
    vi.advanceTimersByTime(2000);
    expect(el.style.minHeight).toBe("1200px");                                      // still kept
    drawn = 1180;
    vi.advanceTimersByTime(250);
    expect([el.style.minHeight, el.style.display]).toEqual(["5px", ""]);            // its own style back
    vi.useRealTimers();
  });

  it("lets go at once when the widget's code failed (no shadow root: the figure shows after all)", async () => {
    const { reserve, releaseWhenDrawn } = await import("../loader");
    document.body.innerHTML = `<x-failed></x-failed>`;
    const el = document.querySelector("x-failed") as HTMLElement;
    reserve(el, 900);
    releaseWhenDrawn(el);
    expect(el.style.minHeight).toBe("");
  });

  it("reserves nothing on a page without widgets", async () => {
    vi.stubGlobal("IntersectionObserver", FakeObserver);
    const { loadWidgetsNearViewport } = await import("../loader");
    document.body.innerHTML = `<p>text</p>`;
    expect(loadWidgetsNearViewport()).toBeNull();
    expect(document.querySelector("[style]")).toBeNull();
  });
});
