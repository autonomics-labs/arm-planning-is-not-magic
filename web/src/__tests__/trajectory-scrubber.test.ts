// @vitest-environment jsdom
// <trajectory-scrubber> (chapter 07): the fixture's claims, the TypeScript uniform timing against Python's, and the DOM.
import { afterAll, beforeAll, describe, expect, it, vi } from "vitest";
import fixture from "../../fixtures/trajectory_scrubber.json";
import { arcPath2, cubicProgress, uniformScalingDuration } from "../core/toppra";
import { mockCanvas } from "./canvas-mock";
import type { TrajectoryScrubberElement } from "../widgets/trajectory-scrubber";

beforeAll(async () => {
  mockCanvas();
  await import("../widgets");
});

afterAll(() => {
  document.body.innerHTML = "";
  vi.useRealTimers();
});

const N = fixture.waypoints.map(String) as ("10" | "20" | "80")[];

describe("trajectory_scrubber.json (exported from demos/07_plan_and_time.py's ToppraTimeParameterizer)", () => {
  it("makes the claims the widget shows", () => {
    const one = N.map((n) => fixture.one_curve.durations[n]);
    const stop = N.map((n) => fixture.stop_at_waypoints[n].duration);
    expect(Math.max(...one) / Math.min(...one)).toBeLessThan(1.01);      // one curve: the waypoint count hardly matters
    expect(stop[0]).toBeLessThan(stop[1]);                               // stopping at each: more waypoints, more time
    expect(stop[1]).toBeLessThan(stop[2]);
    expect(fixture.uniform.duration).toBeGreaterThan(Math.max(...one));  // uniform scaling: safe, not time-optimal
    expect(one.map((d) => d.toFixed(2))).toEqual(["2.20", "2.20", "2.20"]);  // the plan's measured numbers
    expect(stop.map((d) => d.toFixed(2))).toEqual(["5.07", "7.39", "15.09"]);
  });

  it("stores each timing as s(t) every dt, from 0 to 1, never going back", () => {
    const series = [
      { s: fixture.one_curve.s, duration: fixture.one_curve.durations["20"] },
      ...N.map((n) => fixture.stop_at_waypoints[n]),
    ];
    for (const { s, duration } of series) {
      expect(s[0]).toBe(0);
      expect(s[s.length - 1]).toBe(1);
      expect(s.length).toBe(Math.ceil(duration / fixture.dt - 1e-9) + 1);
      for (let i = 1; i < s.length; i++) expect(s[i]).toBeGreaterThanOrEqual(s[i - 1] - 1e-3);
    }
  });

  it("the uniform timing computed here matches Python's", () => {
    const path = arcPath2(fixture.path.a0, fixture.path.a1);
    const T = uniformScalingDuration(path, [fixture.v_max, fixture.v_max], [fixture.a_max, fixture.a_max]);
    expect(Math.abs(T - fixture.uniform.duration)).toBeLessThan(1e-3);
    expect(cubicProgress(0, T)).toBe(0);
    expect(cubicProgress(T / 2, T)).toBeCloseTo(0.5, 12);
    expect(cubicProgress(2 * T, T)).toBe(1);
  });
});

function mount(attrs = ""): TrajectoryScrubberElement {
  document.body.innerHTML = `<trajectory-scrubber ${attrs}></trajectory-scrubber>`;
  return document.querySelector("trajectory-scrubber") as TrajectoryScrubberElement;
}

const press = (el: TrajectoryScrubberElement, group: string, value: string) =>
  (el.shadowRoot!.querySelector(`button[data-group="${group}"][data-value="${value}"]`) as HTMLButtonElement).click();

describe("<trajectory-scrubber>", () => {
  it("starts at 20 waypoints, one curve, and prints all three durations", () => {
    const el = mount();
    const s = el.getState();
    expect([s.waypoints, s.timing, s.t, s.s]).toEqual([20, "one", 0, 0]);
    const text = el.shadowRoot!.getElementById("readout")!.textContent!;
    for (const d of ["2.20 s", "7.39 s", "2.58 s"]) expect(text).toContain(d);
    expect(text).toContain("python demos/07_plan_and_time.py");
  });

  it("more waypoints change only the stop-at-each duration", () => {
    vi.useFakeTimers();
    const el = mount();
    press(el, "waypoints", "80");
    expect(el.getState().durations).toEqual({ one: fixture.one_curve.durations["80"],
      stop: fixture.stop_at_waypoints["80"].duration, uniform: fixture.uniform.duration });
    press(el, "timing", "stop");
    const st = el.getState();
    expect(st.duration.toFixed(2)).toBe("15.09");
    const slider = el.shadowRoot!.getElementById("t-slider") as HTMLInputElement;
    expect(Number(slider.max).toFixed(2)).toBe("15.09");
    vi.advanceTimersByTime(600);                                         // announced once the choice settles
    expect(el.shadowRoot!.getElementById("announce")!.textContent).toContain("80 waypoints, stop at every waypoint: 15.09 seconds");
    const pressed = [...el.shadowRoot!.querySelectorAll('button[aria-pressed="true"]')].map((b) => b.textContent);
    expect(pressed).toEqual(["80", "Stop at every waypoint"]);
    vi.useRealTimers();
  });

  it("scrubbing moves along the same path: s rises with t, and ends at 1", () => {
    const el = mount('data-waypoints="10" data-timing="uniform"');
    const slider = el.shadowRoot!.getElementById("t-slider") as HTMLInputElement;
    const at = (t: number) => {
      slider.value = String(t);
      slider.dispatchEvent(new Event("input"));
      return el.getState();
    };
    const half = at(fixture.uniform.duration / 2);
    expect(half.s).toBeCloseTo(0.5, 2);
    expect(slider.getAttribute("aria-valuetext")).toBe(`${half.t.toFixed(2)} s of ${fixture.uniform.duration.toFixed(2)} s`);
    expect(at(fixture.uniform.duration).s).toBe(1);
    // Stopping at each waypoint: at the moment of a stop the arm is exactly on a waypoint (s = k / 9 for 10 waypoints).
    press(el, "timing", "stop");
    const stopAt = el.progress(fixture.stop_at_waypoints["10"].duration, "stop");
    expect(stopAt).toBe(1);
  });

  it("reads its attributes, and ignores values it doesn't know", () => {
    expect(mount('data-waypoints="80" data-timing="stop"').getState()).toMatchObject({ waypoints: 80, timing: "stop" });
    expect(mount('data-waypoints="7" data-timing="fast"').getState()).toMatchObject({ waypoints: 20, timing: "one" });
  });

  it("plays only when asked, and pauses", () => {
    const el = mount();
    expect(el.getState().playing).toBe(false);
    const play = el.shadowRoot!.getElementById("play") as HTMLButtonElement;
    play.click();
    expect(el.getState().playing).toBe(true);
    expect(play.textContent).toBe("Pause");
    expect(play.hasAttribute("aria-pressed")).toBe(false);   // a label that changes is not also a toggle (APG)
    play.click();
    expect(el.getState().playing).toBe(false);
    expect(play.textContent).toBe("Play");
  });
});

describe("<trajectory-scrubber> playback (review)", () => {
  it("follows a timing changed while it plays: it never runs past the motion it shows", () => {
    const frames: FrameRequestCallback[] = [];
    vi.stubGlobal("requestAnimationFrame", (cb: FrameRequestCallback) => frames.push(cb));
    vi.stubGlobal("cancelAnimationFrame", () => {});
    try {
      const el = document.createElement("trajectory-scrubber") as TrajectoryScrubberElement;
      el.setAttribute("data-timing", "stop");
      el.setAttribute("data-waypoints", "80");
      document.body.append(el);
      const root = el.shadowRoot!;
      (root.getElementById("play") as HTMLButtonElement).click();
      let now = 0;
      const tick = (ms: number) => { now += ms; frames.splice(0).forEach((cb) => cb(now)); };
      tick(0);
      tick(1000);                                                             // 1 s into the 15.09 s timing
      (root.querySelector('button[data-value="one"]') as HTMLButtonElement).click();   // now 2.20 s long
      for (let i = 0; i < 40; i++) tick(250);
      const st = el.getState();
      expect(st.playing).toBe(false);                                         // it reached the end and stopped
      expect(st.t).toBe(st.duration);
      expect(root.getElementById("t-value")!.textContent).toBe("2.20 s of 2.20 s");
      el.remove();
    } finally {
      vi.unstubAllGlobals();
    }
  });
});

describe("v1.4 bug hunt: the first choice, Play at the end, and leaving the page", () => {
  const frameQueue = () => {
    const frames = new Map<number, FrameRequestCallback>();
    let id = 0;
    vi.stubGlobal("requestAnimationFrame", (cb: FrameRequestCallback) => { frames.set(++id, cb); return id; });
    vi.stubGlobal("cancelAnimationFrame", (i: number) => { frames.delete(i); });
    const run = (now: number) => { const due = [...frames.values()]; frames.clear(); due.forEach((f) => f(now)); };
    return { frames, run };
  };

  it("announces the very first waypoint or timing choice, not only the second", () => {
    vi.useFakeTimers();
    const el = mount();
    const announce = el.shadowRoot!.getElementById("announce")!;
    (el.shadowRoot!.querySelector('button[data-group="waypoints"][data-value="80"]') as HTMLButtonElement).click();
    vi.advanceTimersByTime(3000);
    expect(announce.textContent).toMatch(/^80 waypoints, .*seconds$/);
    vi.useRealTimers();
  });

  it("Play after scrubbing to the slider's last stop starts over, as at the end", () => {
    const { run } = frameQueue();
    const el = mount();
    const slider = el.shadowRoot!.getElementById("t-slider") as HTMLInputElement;
    const end = el.getState().duration;
    slider.value = String(Math.floor(end * 100) / 100);   // where a browser's End key or drag snaps: 2.20 of 2.2013 s
    slider.dispatchEvent(new Event("input"));
    (el.shadowRoot!.getElementById("play") as HTMLButtonElement).click();
    run(0); run(100); run(200);
    expect(el.getState().playing).toBe(true);
    expect(el.getState().t).toBeLessThan(0.5);
    el.remove();
    vi.unstubAllGlobals();
  });

  it("leaves no animation frame behind when it is removed while playing", () => {
    const { frames, run } = frameQueue();
    const el = mount();
    run(0);
    (el.shadowRoot!.getElementById("play") as HTMLButtonElement).click();
    run(10); run(30);
    el.remove();
    expect(frames.size).toBe(0);
    vi.unstubAllGlobals();
  });
});
