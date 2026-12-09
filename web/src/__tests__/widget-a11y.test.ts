// @vitest-environment jsdom
// Accessibility behaviour of the widgets (.agent-coord/a11y-audit.md): dark mode follows the page in every browser,
// every pointer interaction has a keyboard path, and screen readers hear verdict changes, not every frame.
import { afterAll, afterEach, beforeAll, describe, expect, it, vi } from "vitest";
import { mockCanvas } from "./canvas-mock";
import { describeCObstacles, type CSpaceTwinElement } from "../widgets/cspace-twin";
import type { EdgeTunnelElement } from "../widgets/edge-tunnel";
import type { PathSmoothingElement } from "../widgets/path-smoothing";
import { Announcer, followPageScheme } from "../widgets/page-theme";
import MANIFEST from "../widgets.json";

// Every widget in the manifest is tested below, except where a test names why one is left out: a new widget is
// covered the day it is added to src/widgets.json.
const ALL = Object.keys(MANIFEST);
// ur5-viewer renders with three.js on its own loop (ur5-viewer-remount.test.ts); planner-stepper schedules frames only
// while it plays, not when it connects.
const DRAWS_ON_CONNECT = ALL.filter((tag) => !["ur5-viewer", "planner-stepper"].includes(tag));
// ur5-viewer's joint sliders are its own (ur5-scene); every other widget's slider uses the shared range rule.
const SHARED_SLIDERS = ALL.filter((tag) => tag !== "ur5-viewer");

beforeAll(async () => {
  mockCanvas();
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

describe("Announcer, read line by line", () => {
  afterEach(() => {
    vi.useRealTimers();
  });

  it("empties its region after speaking, so the message isn't read twice next to the readout (#160)", () => {
    vi.useFakeTimers();
    const region = document.createElement("p");
    const announcer = new Announcer(region, 500, 3000);
    announcer.sayNow("Collision");
    expect(region.textContent).toBe("Collision");
    vi.advanceTimersByTime(3100);
    expect(region.textContent).toBe("");
    announcer.sayNow("Free");
    announcer.cancel(); // the widget went away: nothing is left to clear later
    vi.advanceTimersByTime(3100);
    expect(region.textContent).toBe("Free");
    vi.useRealTimers();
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

describe("<cspace-twin> for a screen reader (#160)", () => {
  afterEach(() => {   // even when a check fails, so the tests after it don't run on fake timers
    vi.unstubAllGlobals();
    vi.useRealTimers();
  });

  it("says what a key press on a plot did: the pose, or what the moved obstacle's C-obstacles block", () => {
    vi.useFakeTimers();
    vi.stubGlobal("requestAnimationFrame", (f: FrameRequestCallback) => setTimeout(() => f(0), 0));
    document.body.innerHTML = `<cspace-twin data-q="0.1,0.2"></cspace-twin>`;
    const el = document.querySelector("cspace-twin") as CSpaceTwinElement;
    const ws = el.shadowRoot!.getElementById("ws-canvas")!;
    const said = () => el.shadowRoot!.getElementById("announce")!.textContent;
    vi.advanceTimersByTime(600);

    key(ws, "ArrowRight");
    vi.advanceTimersByTime(600);
    expect(said()).toMatch(/^Shoulder 0\.15 rad, elbow 0\.20 rad\. (Free: clearance|Collision)/);

    key(ws, "o");
    expect(said()).toMatch(/selected/);
    key(ws, "ArrowLeft");
    vi.advanceTimersByTime(600);
    expect(said()).toMatch(
      /^Obstacle 1 at \(-?\d\.\d\d, -?\d\.\d\d\) m\. C-obstacles cover \d+ % of C-space\. At \d+ % of shoulder angles no elbow angle is free; at \d+ % of elbow angles no shoulder angle is free\.$/,
    );
    vi.unstubAllGlobals();
    vi.useRealTimers();
  });

  it("counts the blocked shoulder angles (columns) and elbow angles (rows) of the grid", () => {
    const occupied = new Uint8Array(16);
    for (let r = 0; r < 4; r++) occupied[r * 4] = 1; // every elbow angle collides at the first shoulder angle
    for (let c = 0; c < 4; c++) occupied[2 * 4 + c] = 1; // every shoulder angle collides at the third elbow angle
    expect(describeCObstacles({ n: 4, min: -Math.PI, max: Math.PI, occupied })).toBe(
      "C-obstacles cover 44 % of C-space. At 25 % of shoulder angles no elbow angle is free; " +
        "at 25 % of elbow angles no shoulder angle is free.",
    );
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

describe("widget lifecycle", () => {
  it.each(DRAWS_ON_CONNECT)("%s: removing it cancels its pending frame", (tag) => {
    const cancel = vi.spyOn(globalThis, "cancelAnimationFrame");
    document.body.innerHTML = `<${tag}></${tag}>`; // connecting draws the first frame at once (#158) ...
    (document.body.firstElementChild as HTMLElement & { attributeChangedCallback(): void }).attributeChangedCallback();
    document.body.innerHTML = ""; // ... so the frame to cancel is the redraw an attribute change scheduled
    expect(cancel).toHaveBeenCalled();
    cancel.mockRestore();
  });
});

describe("tapToEdit (touch screens)", () => {
  // jsdom has neither matchMedia nor pointer capture; a MouseEvent with pointerType "touch" stands in for a finger.
  const touch = (target: EventTarget, type: string, x: number, y: number) =>
    target.dispatchEvent(Object.assign(new MouseEvent(type, { clientX: x, clientY: y, bubbles: true, composed: true }),
      { pointerType: "touch", pointerId: 1 }));

  beforeAll(() => {
    const proto = HTMLElement.prototype as unknown as Record<string, unknown>;
    for (const name of ["setPointerCapture", "releasePointerCapture"]) proto[name] ??= () => {};
    proto.hasPointerCapture ??= () => false;
  });

  it("a tap on a plot lets it take every drag (chip shown); a drag doesn't; a tap elsewhere hands scrolling back", () => {
    const original = window.matchMedia;
    window.matchMedia = ((query: string) => ({
      matches: query.includes("coarse"), media: query, addEventListener() {}, removeEventListener() {},
    })) as unknown as typeof window.matchMedia;
    try {
      document.body.innerHTML = `<cspace-twin></cspace-twin><p id="outside">text</p>`;
      const el = document.querySelector("cspace-twin")!;
      const ws = el.shadowRoot!.getElementById("ws-canvas")!;
      const chip = ws.nextElementSibling as HTMLElement;
      expect(chip.className).toBe("edit-chip");
      expect(chip.hidden).toBe(true);

      touch(ws, "pointerdown", 100, 100);
      touch(ws, "pointerup", 100, 160);            // a 60 px swipe: not a tap
      expect(ws.hasAttribute("data-editing")).toBe(false);

      touch(ws, "pointerdown", 100, 100);
      touch(ws, "pointerup", 103, 102);            // a tap
      expect(ws.hasAttribute("data-editing")).toBe(true);
      expect(chip.hidden).toBe(false);

      touch(document.getElementById("outside")!, "pointerdown", 5, 5);
      expect(ws.hasAttribute("data-editing")).toBe(false);
      expect(chip.hidden).toBe(true);

      document.body.innerHTML = "";                // leaving the page removes the chip again
      expect(el.shadowRoot!.querySelector(".edit-chip")).toBeNull();
    } finally {
      window.matchMedia = original;
    }
  });

  it("changes nothing for a mouse or pen (no coarse pointer)", () => {
    document.body.innerHTML = `<edge-tunnel></edge-tunnel>`;
    const root = document.querySelector("edge-tunnel")!.shadowRoot!;
    expect(root.querySelector(".edit-chip")).toBeNull();
    document.body.innerHTML = "";
  });
});

describe("target size (#93)", () => {
  // Every widget with a slider includes the shared rule, so no slider falls back to the browser's 16 px track.
  // (tools/site_smoke.py measures the real sliders in Chromium too.)
  it.each(SHARED_SLIDERS)(
    "%s: every slider is at least 24 px tall",
    async (tag) => {
      const { RANGE_TARGET_CSS } = await import("../widgets/page-theme");
      document.body.innerHTML = `<${tag}></${tag}>`;
      const root = document.querySelector(tag)!.shadowRoot!;
      expect(root.querySelectorAll('input[type="range"]').length).toBeGreaterThan(0);
      const css = [...root.querySelectorAll("style")].map((style) => style.textContent).join("\n");
      expect(css).toContain(RANGE_TARGET_CSS);
      expect(RANGE_TARGET_CSS).toMatch(/input\[type="range"\] \{ min-height: 24px; \}/);
    },
  );

  it("cspace-twin's prompt names the base by its shape, not a colour that flips in dark mode", () => {
    document.body.innerHTML = "<cspace-twin></cspace-twin>";
    const text = document.querySelector("cspace-twin")!.shadowRoot!.textContent!;
    expect(text).toContain("square shoulder base at (0, 0)");
    expect(text).not.toMatch(/\b(black|white) base\b/);
  });
});

describe("spoken slider values (persona pre-flight F1)", () => {
  // A screen reader reads aria-valuetext instead of the raw value: words and a unit ("shoulder angle -0.55 radians"),
  // never a bare "-0.5516", and it follows the slider as it moves.
  const flush = () => new Promise((resolve) => setTimeout(resolve, 60));   // widgets that redraw on the next frame

  it.each(SHARED_SLIDERS)("%s: every slider says its value in words, and keeps saying it as it moves", async (tag) => {
    document.body.innerHTML = `<${tag}></${tag}>`;
    await flush();
    const sliders = [...document.querySelector(tag)!.shadowRoot!.querySelectorAll<HTMLInputElement>('input[type="range"]')]
      .filter((s) => !s.closest("[hidden]") && !s.hidden);
    expect(sliders.length).toBeGreaterThan(0);
    for (const slider of sliders) {
      const before = slider.getAttribute("aria-valuetext") ?? "";
      expect(before, `${tag} #${slider.id}`).toMatch(/[A-Za-z]/);
      const target = Number(slider.value) === Number(slider.max) ? slider.min : slider.max;
      slider.value = target;
      slider.dispatchEvent(new Event("input", { bubbles: true }));
      slider.dispatchEvent(new Event("change", { bubbles: true }));
      await flush();
      const after = slider.getAttribute("aria-valuetext") ?? "";
      expect(after, `${tag} #${slider.id} after moving to ${target}`).toMatch(/[A-Za-z]/);
      expect(after, `${tag} #${slider.id} after moving to ${target}`).not.toBe(before);
    }
  });
});
