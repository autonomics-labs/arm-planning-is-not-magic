// @vitest-environment jsdom
// <toppra-phase-plane>'s presets: chapter 08's, and appendix A2's (#109), where only the acceleration LPs decide.
import { afterAll, beforeAll, describe, expect, it, vi } from "vitest";
import { mockCanvas } from "./canvas-mock";
import type { ToppraPhasePlaneElement } from "../widgets/toppra-phase-plane";

beforeAll(async () => {
  mockCanvas();
  await import("../widgets");
});

afterAll(() => {
  document.body.innerHTML = "";
  vi.restoreAllMocks();
});

const mount = (attributes: string) => {
  document.body.innerHTML = `<toppra-phase-plane ${attributes}></toppra-phase-plane>`;
  return document.querySelector("toppra-phase-plane") as ToppraPhasePlaneElement;
};

describe("<toppra-phase-plane> presets", () => {
  it.each(["", 'data-preset="chapter08"', 'data-preset="no-such-preset"'])(
    "%s: chapter 08's limits (the default, and the fallback for an unknown name)",
    (attributes) => {
      expect(mount(attributes).getState()).toMatchObject({ vMax: 1, aMax: 2 });
    },
  );

  it("chapter08: 200 intervals, no grid slider, chapter 08's readout", () => {
    const ch08 = mount('data-preset="chapter08"');
    expect(ch08.getState()).toMatchObject({ intervals: 200, lps: 600 });
    expect(ch08.getState().duration).toBeCloseTo(2.2, 2);
    expect(ch08.shadowRoot!.querySelectorAll('input[type="range"]')).toHaveLength(2);   // no grid slider, not even hidden
    expect(ch08.shadowRoot!.getElementById("readout")!.textContent).toMatch(/rides the can still stop curve/);
  });

  it("appendixA2: 8 intervals, 24 LPs; within a_max at the 9 gridpoints, 96 % over between them", () => {
    const a2 = mount('data-preset="appendixA2"');
    const state = a2.getState();
    expect(state).toMatchObject({ vMax: 3, aMax: 2, intervals: 8, lps: 24 });
    expect(state.duration).toBeCloseTo(2.14, 2);                       // the numbers in docs/A2's caption
    expect(state.maxAccAtGridpoints).toBeCloseTo(2.0, 3);
    expect(state.maxAccBetween).toBeCloseTo(3.92, 2);
    const root = a2.shadowRoot!;
    expect(root.querySelectorAll('input[type="range"]')).toHaveLength(3);
    expect(root.getElementById("readout")!.textContent).toMatch(/8 intervals: TOPP-RA solves 24 small LPs.*\(96 % over\)/s);
    expect(root.getElementById("prompt")!.textContent).toMatch(/Slide the grid to\s+64/);
  });

  it("appendixA2's grid slider: more gridpoints, more LPs, a smaller overshoot, about the same duration", () => {
    const a2 = mount('data-preset="appendixA2"');
    const before = a2.getState();
    const slider = a2.shadowRoot!.getElementById("grid-slider") as HTMLInputElement;
    slider.value = "7";                                                 // GRID_CHOICES[7] = 64
    slider.dispatchEvent(new Event("input"));
    const after = a2.getState();
    expect(after).toMatchObject({ intervals: 64, lps: 192 });
    expect(after.maxAccBetween).toBeCloseTo(2.23, 2);
    expect(Math.abs(after.duration - before.duration)).toBeLessThan(0.06);
    expect(slider.getAttribute("aria-valuetext")).toBe("64 intervals, 192 LPs");
    expect(mount('data-preset="appendixA2" data-intervals="32"').getState().maxAccBetween).toBeCloseTo(2.47, 2);
  });

  it("switching the preset adds or removes the grid slider, and restores chapter 08's grid", () => {
    const widget = mount('data-preset="appendixA2"');
    widget.setAttribute("data-preset", "chapter08");
    expect(widget.shadowRoot!.getElementById("grid-slider")).toBeNull();
    expect(widget.getState()).toMatchObject({ intervals: 200 });
    widget.setAttribute("data-preset", "appendixA2");
    expect(widget.shadowRoot!.querySelectorAll("#grid-slider")).toHaveLength(1);
    expect(widget.getState()).toMatchObject({ intervals: 8 });
  });
});
