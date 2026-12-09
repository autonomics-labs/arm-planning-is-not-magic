// @vitest-environment jsdom
import { afterAll, beforeAll, describe, expect, it, vi } from "vitest";
import { mockCanvas } from "./canvas-mock";
import type { CSpaceTwinElement } from "../widgets/cspace-twin";

beforeAll(mockCanvas);

afterAll(() => {
  document.body.innerHTML = "";
  vi.restoreAllMocks();
});

describe("<cspace-twin> web component", () => {
  it("registers the custom element, upgrades with fallback hidden, and updates state", async () => {
    await import("../widgets"); // registers every widget in src/widgets.json
    const { CSpaceTwinElement } = await import("../widgets/cspace-twin");
    expect(customElements.get("cspace-twin")).toBe(CSpaceTwinElement);

    document.body.innerHTML = `
      <cspace-twin data-preset="chapter01" data-q="0.85,-0.55">
        <img src="figures/01_cspace_2link_twin.png" alt="Fallback">
      </cspace-twin>
    `;
    const el = document.querySelector("cspace-twin") as CSpaceTwinElement;
    expect(el).toBeTruthy();
    expect(el.shadowRoot).not.toBeNull();
    // No <slot> means light-DOM fallback <img> is not rendered once upgraded
    expect(el.shadowRoot!.querySelector("slot")).toBeNull();

    const state = el.getState();
    expect(state.q[0]).toBeCloseTo(0.85, 6);
    expect(state.q[1]).toBeCloseTo(-0.55, 6);
    expect(state.inCollision).toBe(true);

    el.setAttribute("data-q", "-0.55,0.95");
    expect(el.getState().inCollision).toBe(false);

    // Clicking "Test hit" moves to [0.85, -0.55], triggering collision
    const hitBtn = el.shadowRoot!.getElementById("hit-btn") as HTMLButtonElement;
    hitBtn.click();
    expect(el.getState().inCollision).toBe(true);
    expect(el.getState().q[0]).toBeCloseTo(0.85, 6);

    // Clicking "Flip elbow" keeps the same EE pose while switching the elbow sign
    const before = el.getState().q;
    (el.shadowRoot!.getElementById("flip-btn") as HTMLButtonElement).click();
    const afterFlip = el.getState().q;
    expect(Math.sign(afterFlip[1])).toBe(-Math.sign(before[1]));

    // Clicking "Reset" restores default safe Chapter 01 pose and obstacle radius
    const rSlider = el.shadowRoot!.getElementById("r1-slider") as HTMLInputElement;
    rSlider.value = "0.42";
    rSlider.dispatchEvent(new Event("input"));
    expect(el.getState().obstacles[0].r).toBeCloseTo(0.42, 4);

    (el.shadowRoot!.getElementById("reset-btn") as HTMLButtonElement).click();
    expect(el.getState().obstacles[0].r).toBeCloseTo(0.25, 4);
    expect(el.getState().inCollision).toBe(false);
  });

  it("draws its first frame as it connects: the readout is filled before the browser can paint (#158)", async () => {
    await import("../widgets");
    // Animation frames that never come: only a draw made while connecting can fill the readout.
    const raf = vi.spyOn(window, "requestAnimationFrame").mockImplementation(() => 1);
    for (const tag of ["cspace-twin", "edge-tunnel", "path-smoothing"]) {
      const el = document.createElement(tag);
      document.body.appendChild(el);
      expect(el.shadowRoot!.getElementById("readout")!.textContent!.trim(), tag).not.toBe("");
      el.remove();
    }
    raf.mockRestore();
  });
});
