// @vitest-environment jsdom
// Accessibility behaviour of the widgets (.agent-coord/a11y-audit.md): dark mode follows the page in every browser,
// every pointer interaction has a keyboard path, and screen readers hear verdict changes, not every frame.
import { afterAll, beforeAll, describe, expect, it, vi } from "vitest";
import type { CSpaceTwinElement } from "../widgets/cspace-twin";
import type { EdgeTunnelElement } from "../widgets/edge-tunnel";
import type { PathSmoothingElement } from "../widgets/path-smoothing";
import { Announcer, followPageScheme } from "../widgets/page-theme";

const noop = () => {};
// A 2D context where every method is a no-op (the widgets draw a lot; the tests only care about behaviour).
const mockCtx = new Proxy(
  {
    createImageData: (w: number, h: number) => ({ width: w, height: h, data: new Uint8ClampedArray(w * h * 4) }),
    measureText: () => ({ width: 10 }),
  } as Record<string, unknown>,
  { get: (target, key: string) => (key in target ? target[key] : noop), set: () => true },
);

beforeAll(async () => {
  vi.spyOn(HTMLCanvasElement.prototype, "getContext").mockImplementation(() => mockCtx as never);
  await import("../widgets");
});

afterAll(() => {
  document.body.innerHTML = "";
  document.body.removeAttribute("data-md-color-scheme");
  vi.restoreAllMocks();
});

const key = (target: Element, k: string, shiftKey = false) =>
  target.dispatchEvent(new KeyboardEvent("keydown", { key: k, shiftKey, bubbles: true, cancelable: true }));

describe("followPageScheme", () => {
  it("mirrors Material's palette switch onto the host as data-dark and stops when asked", async () => {
    const host = document.createElement("div");
    const changed = vi.fn();
    document.body.setAttribute("data-md-color-scheme", "default");
    const stop = followPageScheme(host, changed);
    expect(host.hasAttribute("data-dark")).toBe(false);

    document.body.setAttribute("data-md-color-scheme", "slate");
    await Promise.resolve(); // MutationObserver callbacks are microtasks
    expect(host.hasAttribute("data-dark")).toBe(true);
    expect(changed).toHaveBeenCalledTimes(1);

    stop();
    document.body.setAttribute("data-md-color-scheme", "default");
    await Promise.resolve();
    expect(host.hasAttribute("data-dark")).toBe(true); // no longer watching
  });
});

describe("Announcer", () => {
  it("speaks once after things settle, never repeats itself, and stays quiet for primed messages", () => {
    vi.useFakeTimers();
    const region = document.createElement("p");
    const announcer = new Announcer(region, 500);
    announcer.prime("Free");
    announcer.say("Collision");
    announcer.say("Free");                  // flickered back before settling
    vi.advanceTimersByTime(600);
    expect(region.textContent).toBe("");    // "Free" was already known: nothing new to say
    for (let i = 0; i < 10; i++) announcer.say(`Collision ${i}`);
    vi.advanceTimersByTime(600);
    expect(region.textContent).toBe("Collision 9");
    vi.useRealTimers();
  });
});

describe("widget markup", () => {
  it.each(["cspace-twin", "edge-tunnel", "path-smoothing"])("%s: no :host-context, focusable labelled plots with help, quiet readout", (tag) => {
    document.body.innerHTML = `<${tag}></${tag}>`;
    const root = document.querySelector(tag)!.shadowRoot!;
    const css = root.querySelector("style")!.textContent!;
    expect(css).not.toContain(":host-context"); // Chromium-only; a selector list containing it breaks elsewhere
    expect(css).toContain(":host([data-dark])");
    expect(css).toContain("canvas:focus-visible");
    for (const canvas of root.querySelectorAll("canvas")) {
      expect(canvas.getAttribute("tabindex")).toBe("0");
      expect(canvas.getAttribute("role")).toBe("application");
      expect(canvas.getAttribute("aria-label")).toBeTruthy();
      expect(root.getElementById(canvas.getAttribute("aria-describedby")!)?.textContent).toMatch(/Keyboard/);
    }
    expect(root.getElementById("readout")!.hasAttribute("aria-live")).toBe(false);
    expect(root.querySelector(".sr[aria-live='polite']")).not.toBeNull();
  });
});

describe("<cspace-twin> keyboard", () => {
  it("arrows pose the arm; O selects an obstacle so the arrows move it; Esc releases it", () => {
    document.body.innerHTML = `<cspace-twin data-q="0.1,0.2"></cspace-twin>`;
    const el = document.querySelector("cspace-twin") as CSpaceTwinElement;
    const ws = el.shadowRoot!.getElementById("ws-canvas")!;
    const before = el.getState();

    key(ws, "ArrowRight");
    expect(el.getState().q[0]).toBeCloseTo(before.q[0] + 0.05, 9);

    key(ws, "o");
    key(ws, "ArrowUp", true);
    const moved = el.getState();
    expect(moved.obstacles[0].cy).toBeCloseTo(before.obstacles[0].cy + 0.15, 9);
    expect(moved.q[1]).toBeCloseTo(before.q[1], 9); // the arm stayed put

    key(ws, "o"); // next obstacle
    key(ws, "ArrowLeft");
    expect(el.getState().obstacles[1].cx).toBeCloseTo(before.obstacles[1].cx - 0.05, 9);

    key(ws, "Escape");
    key(ws, "ArrowUp");
    expect(el.getState().q[1]).toBeCloseTo(before.q[1] + 0.05, 9);
    expect(el.getState().obstacles[1].cy).toBeCloseTo(before.obstacles[1].cy, 9);
  });
});

describe("<edge-tunnel> keyboard", () => {
  it("1 / 2 pick the endpoint the arrows move; arrows in the workspace move the wall", () => {
    document.body.innerHTML = `<edge-tunnel></edge-tunnel>`;
    const el = document.querySelector("edge-tunnel") as EdgeTunnelElement;
    const cs = el.shadowRoot!.getElementById("cs-canvas")!;
    const ws = el.shadowRoot!.getElementById("ws-canvas")!;
    const before = el.getState();

    key(cs, "ArrowRight");
    expect(el.getState().qStart[0]).toBeCloseTo(before.qStart[0] + 0.05, 9);
    key(cs, "2");
    key(cs, "ArrowDown", true);
    expect(el.getState().qGoal[1]).toBeCloseTo(before.qGoal[1] - 0.15, 9);
    expect(el.getState().qStart[1]).toBeCloseTo(before.qStart[1], 9);

    const wall = el["arm"].obstacles[0];
    const cx = wall.cx;
    key(ws, "ArrowLeft");
    expect(el["arm"].obstacles[0].cx).toBeCloseTo(cx - 0.05, 9);
  });
});

describe("<path-smoothing> keyboard", () => {
  it("O selects an obstacle so the arrows move it; arrows in C-space move a probe; Esc releases", () => {
    document.body.innerHTML = `<path-smoothing></path-smoothing>`;
    const el = document.querySelector("path-smoothing") as PathSmoothingElement;
    const ws = el.shadowRoot!.getElementById("ws-canvas")!;
    const cs = el.shadowRoot!.getElementById("cs-canvas")!;
    const obstacles = () => el["arm"].obstacles;
    const before = obstacles().map((o) => ({ ...o }));

    key(ws, "ArrowRight"); // nothing selected: nothing moves
    expect(obstacles()[0].cx).toBeCloseTo(before[0].cx, 9);
    key(ws, "o");
    key(ws, "ArrowRight");
    expect(obstacles()[0].cx).toBeCloseTo(before[0].cx + 0.05, 9);
    key(ws, "o");
    key(ws, "ArrowDown", true);
    expect(obstacles()[1].cy).toBeCloseTo(before[1].cy - 0.15, 9);
    key(ws, "Escape");
    key(ws, "ArrowDown");
    expect(obstacles()[1].cy).toBeCloseTo(before[1].cy - 0.15, 9);

    expect(el["qHover"]).toBeNull();
    key(cs, "ArrowUp");
    expect(el["qHover"]).not.toBeNull();
    key(cs, "Escape");
    expect(el["qHover"]).toBeNull();
  });
});
