// @vitest-environment jsdom
// <ruckig-vs-toppra> (chapter 09): Ruckig recomputed here against the real wrapper's durations (demo 09), and the DOM.
import { readFileSync } from "node:fs";
import { resolve } from "node:path";
import { afterAll, beforeAll, describe, expect, it, vi } from "vitest";
import fixture from "../../fixtures/ruckig_vs_toppra.json";
import { ruckigWaypoints } from "../core/toppra";
import { mockCanvas } from "./canvas-mock";
import type { RuckigVsToppraElement } from "../widgets/ruckig-vs-toppra";

beforeAll(async () => {
  mockCanvas();
  await import("../widgets");
});

afterAll(() => {
  document.body.innerHTML = "";
  vi.useRealTimers();
});

const six = (x: number) => Array.from({ length: 6 }, () => x);
const timing = (j: number) => ruckigWaypoints(fixture.path, six(fixture.v_max), six(fixture.a_max), six(j));

describe("ruckigWaypoints (this repo's Ruckig wrapper: one scurve() per straight segment)", () => {
  it.each(fixture.ruckig.map((r) => [r.j_max, r.duration]))("j_max %d: the real wrapper's duration (%f s)", (j, duration) => {
    expect(Math.abs(timing(j).duration - duration)).toBeLessThan(2e-3);
  });

  it("starts and ends at the waypoints, and stops at q_mid", () => {
    const r = timing(5);
    expect(r.at(0).q).toEqual(fixture.path[0]);
    expect(r.at(r.duration).q).toEqual(fixture.path[2]);
    const mid = r.at(r.segments[1].t0);
    mid.q.forEach((q, i) => expect(q).toBeCloseTo(fixture.path[1][i], 9));
    mid.qd.forEach((v) => expect(Math.abs(v)).toBeLessThan(1e-9));              // at rest: the stop at q_mid
  });

  it("never exceeds the jerk limit on any joint", () => {
    const j = 5, r = timing(j), dt = 1e-4;
    for (let t = dt; t < r.duration - dt; t += 0.01) {
      const a0 = r.at(t).qdd, a1 = r.at(t + dt).qdd;
      a0.forEach((a, i) => expect(Math.abs(a1[i] - a) / dt).toBeLessThan(j * 1.001 + 1e-6));
    }
  });

  it("with jerk nearly free, Ruckig takes what TOPP-RA's stop at q_mid takes (docs/09, Break-it 1)", () => {
    expect(Math.abs(timing(1000).duration - fixture.topp_stop_at_q_mid.duration)).toBeLessThan(0.01);
  });
});

function mount(attrs = ""): RuckigVsToppraElement {
  document.body.innerHTML = `<ruckig-vs-toppra ${attrs}></ruckig-vs-toppra>`;
  return document.querySelector("ruckig-vs-toppra") as RuckigVsToppraElement;
}

const slide = (el: RuckigVsToppraElement, log10j: number) => {
  const input = el.shadowRoot!.getElementById("j-slider") as HTMLInputElement;
  input.value = String(log10j);
  input.dispatchEvent(new Event("input"));
};

describe("<ruckig-vs-toppra>", () => {
  it("starts as demo 09 and splits Ruckig's extra time into the stop and the jerk limit", () => {
    const el = mount();
    const s = el.getState();
    expect(s.ruckig.toFixed(2)).toBe("2.61");                 // demo 09 prints 2.61 s
    expect(s.toppOneCurve.toFixed(2)).toBe("1.20");
    expect(s.toppStop.toFixed(2)).toBe("1.67");
    expect(s.stopCost.toFixed(2)).toBe("0.47");
    expect(s.jerkCost.toFixed(2)).toBe("0.94");
    expect(s.command).toBe("python demos/09_toppra_vs_ruckig.py");
    const text = el.shadowRoot!.getElementById("readout")!.textContent!;
    for (const part of ["2.61 s", "1.20 s", "1.67 s", "0.47 s", "0.94 s", "∞", "≤ 5.0 rad/s³"]) expect(text).toContain(part);
  });

  it("follows the chapter's Break-its: j_max 1 and 1000", () => {
    vi.useFakeTimers();
    const el = mount();
    slide(el, 0);
    expect(el.getState().ruckig.toFixed(2)).toBe("4.46");    // docs/09 Break-it 2: "4.46 s"
    expect(el.getState().command).toBe("python demos/09_toppra_vs_ruckig.py --j-max 1");
    const input = el.shadowRoot!.getElementById("j-slider") as HTMLInputElement;
    expect(input.getAttribute("aria-valuetext")).toBe("1.0 rad/s³");
    slide(el, 3);
    expect(el.getState().jerkCost).toBeLessThan(0.01);         // nearly free jerk: only the stop is left
    expect(el.getState().command).toBe("python demos/09_toppra_vs_ruckig.py --j-max 1000");
    vi.advanceTimersByTime(600);
    expect(el.shadowRoot!.getElementById("announce")!.textContent).toMatch(/^Ruckig 1\.67 seconds: 0\.47 for the stop/);
    (el.shadowRoot!.getElementById("reset") as HTMLButtonElement).click();
    expect(el.getState().jMax).toBe(5);
    vi.useRealTimers();
  });

  it("reads data-j-max, clamped to the slider's 1-1000", () => {
    expect(mount('data-j-max="12"').getState().jMax).toBe(12);
    expect(mount('data-j-max="5000"').getState().jMax).toBe(1000);
    expect(mount('data-j-max="-3"').getState().jMax).toBe(5);
  });
});

describe("data-preset (#109): demo 09's default and the chapter's two Break-its", () => {
  const chapter = readFileSync(resolve(__dirname, "../../../docs/09_ruckig_vs_toppra.md"), "utf8");

  it("chapter09 is demo 09's j_max, the default, and the fallback for an unknown name", () => {
    for (const attributes of ["", 'data-preset="chapter09"', 'data-preset="no-such-preset"']) {
      expect(mount(attributes).getState().jMax).toBe(5);
    }
    expect(chapter).toContain('<ruckig-vs-toppra data-preset="chapter09">');   // the chapter embeds it
  });

  it("each Break-it preset shows what the chapter says you should see", () => {
    const free = mount('data-preset="chapter09-break-it-1"').getState();
    expect(free.jMax).toBe(1000);
    expect(free.ruckig.toFixed(2)).toBe("1.67");                              // "Ruckig drop to `1.67 s`"
    expect(Math.abs(free.ruckig - free.toppStop)).toBeLessThan(0.01);         // "exactly TOPP-RA's time with the same stop"
    const gentle = mount('data-preset="chapter09-break-it-2"').getState();
    expect(gentle.jMax).toBe(1);
    expect(gentle.ruckig.toFixed(2)).toBe("4.46");                            // "`4.46 s`"
    expect(gentle.ruckigPeakAcc.toFixed(2)).toBe("0.58");                     // "a peak acceleration of only `0.58`"
    for (const j of [1000, 1]) expect(chapter).toContain(`python demos/09_toppra_vs_ruckig.py --j-max ${j}\``);
  });

  it("an explicit data-j-max wins over the preset", () => {
    expect(mount('data-preset="chapter09-break-it-2" data-j-max="12"').getState().jMax).toBe(12);
  });
});

describe("<toppra-phase-plane> (chapter 08) no longer carries the S-curve: it lives in chapter 09's widget", () => {
  it("has the v_max and a_max sliders only", () => {
    document.body.innerHTML = "<toppra-phase-plane></toppra-phase-plane>";
    const root = document.querySelector("toppra-phase-plane")!.shadowRoot!;
    expect([...root.querySelectorAll('input[type="range"]')].map((i) => i.id)).toEqual(["v-slider", "a-slider"]);
    expect(root.textContent).not.toMatch(/S-curve|j_max/);
  });
});

describe("<ruckig-vs-toppra> review fixes", () => {
  it("names, in its terminal command, the j_max its numbers were computed with", () => {
    const el = mount("");
    const input = el.shadowRoot!.getElementById("j-slider") as HTMLInputElement;
    input.value = "0.7";                                                 // 10^0.7 = 5.0119: shown as "5.0"
    input.dispatchEvent(new Event("input"));
    expect(el.getState().jMax).toBe(5);
    expect(el.getState().command).toBe("python demos/09_toppra_vs_ruckig.py");
    input.value = "1.37";                                                // 23.44...: shown as "23"
    input.dispatchEvent(new Event("input"));
    expect(el.getState().jMax).toBe(23);
    expect(el.getState().command).toBe("python demos/09_toppra_vs_ruckig.py --j-max 23");
  });

  it("labels every column and row of its table (no empty header cell)", () => {
    const table = mount("").shadowRoot!.querySelector("table")!;
    for (const th of table.querySelectorAll("th")) expect(th.textContent!.trim()).not.toBe("");
    expect([...table.querySelectorAll('th[scope="row"]')].map((th) => th.textContent)).toEqual(
      ["TOPP-RA, one curve", "TOPP-RA, stop at q_mid", "Ruckig"]);
  });
});

describe("keyboard, odd preset names and narrow screens (v1.4 bug hunt)", () => {
  const step = (el: RuckigVsToppraElement, delta: number, times: number) => {
    const slider = el.shadowRoot!.getElementById("j-slider") as HTMLInputElement;
    const seen = new Set<number>();
    for (let i = 0; i < times; i++) {   // what an arrow key does: the slider's own value, one 0.01 step at a time
      slider.value = String(Math.round((Number(slider.value) + delta) * 100) / 100);
      slider.dispatchEvent(new Event("input"));
      seen.add(el.getState().jMax);
    }
    return [...seen];
  };

  it("arrow keys keep moving j_max where one step is smaller than the shown rounding (near 1 and 10-22)", () => {
    expect(Math.max(...step(mount(), 0.01, 40))).toBeGreaterThanOrEqual(12);     // from 5: used to stop at 10
    expect(Math.max(...step(mount('data-preset="chapter09-break-it-2"'), 0.01, 10))).toBeGreaterThan(1);  // from 1
    expect(Math.min(...step(mount('data-preset="chapter09-break-it-1"'), -0.01, 300))).toBeLessThan(2);   // from 1000
  });

  it.each(["toString", "constructor", "__proto__", "hasOwnProperty", "valueOf"])(
    "a preset named %s falls back to chapter09 instead of breaking the readout", (name) => {
      const st = mount(`data-preset="${name}"`).getState();
      expect(st.jMax).toBe(5);
      expect(Number.isFinite(st.ruckig)).toBe(true);
      expect(st.command).toBe(mount('data-preset="chapter09"').getState().command);
    });

  it("its readout, which scrolls sideways on a narrow screen, can be reached and scrolled by keyboard", () => {
    const readout = mount().shadowRoot!.getElementById("readout")!;
    expect(readout.getAttribute("tabindex")).toBe("0");
    expect(readout.getAttribute("role")).toBe("region");
    expect(readout.getAttribute("aria-label")).toBeTruthy();
  });
});

it("says its peaks are exact where the terminal estimates them (demo 09 prints Ruckig's 1.71 as 1.69)", () => {
  const el = mount();
  expect(el.getState().ruckigPeakAcc.toFixed(2)).toBe("1.71");
  expect(el.shadowRoot!.getElementById("readout")!.textContent!.replace(/\s+/g, " ")).toContain("at its default j_max of 5, Ruckig's 1.71 rad/s² prints as 1.69");
});
