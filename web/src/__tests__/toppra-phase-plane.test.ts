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
      expect(mount(attributes).getState()).toMatchObject({ vMax: 1, aMax: 2, jMax: 5 });
    },
  );

  it("appendixA2: the velocity limit is out of the way, so the acceleration LPs alone set the time", () => {
    const a2 = mount('data-preset="appendixA2"');
    expect(a2.getState()).toMatchObject({ vMax: 3, aMax: 2, jMax: 5 });
    const duration = a2.getState().duration;
    expect(duration).toBeCloseTo(2.19, 2);                                    // the number in docs/A2's caption
    expect(mount('data-preset="appendixA2" data-v-max="10"').getState().duration).toBeCloseTo(duration, 6);
    expect(mount('data-preset="appendixA2" data-v-max="1.2"').getState().duration).toBeCloseTo(duration, 6);
    expect(mount('data-preset="chapter08"').getState().duration).toBeCloseTo(duration + 0.01, 2);
    expect(mount('data-preset="appendixA2" data-v-max="0.5"').getState().duration).toBeGreaterThan(duration + 0.9);
    const readout = mount('data-preset="appendixA2"').shadowRoot!.getElementById("readout")!.textContent!;
    expect(readout).toMatch(/rides the can still stop curve \(TOPP-RA's backward pass\)/);
  });
});
