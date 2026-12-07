// @vitest-environment jsdom
import { afterAll, beforeAll, describe, expect, it, vi } from "vitest";
import type { PlannerStepperElement } from "../widgets/planner-stepper";

const noop = () => {};
const mockCtx = {
  clearRect: noop, fillRect: noop, beginPath: noop, moveTo: noop, lineTo: noop, arc: noop, stroke: noop,
  fill: noop, setLineDash: noop, fillText: noop, drawImage: noop,
};

beforeAll(() => {
  vi.spyOn(HTMLCanvasElement.prototype, "getContext").mockImplementation(() => mockCtx as never);
});

afterAll(() => {
  document.body.innerHTML = "";
  vi.restoreAllMocks();
});

const click = (el: PlannerStepperElement, selector: string) =>
  (el.shadowRoot!.querySelector(selector) as HTMLButtonElement).click();

describe("<planner-stepper> web component", () => {
  it("registers, upgrades over its fallback image, and starts at the chapter 05 default", async () => {
    const { PlannerStepperElement } = await import("../widgets");
    expect(customElements.get("planner-stepper")).toBe(PlannerStepperElement);

    document.body.innerHTML = `
      <planner-stepper data-preset="chapter05">
        <img src="figures/05_sampling_planners.png" alt="Fallback">
      </planner-stepper>`;
    const el = document.querySelector("planner-stepper") as PlannerStepperElement;
    expect(el.shadowRoot!.querySelector("slot")).toBeNull(); // fallback <img> is hidden once upgraded
    const state = el.getState();
    expect(state.config).toMatchObject({ planner: "RRT", scene: "single_disk", seed: 1, stepSize: 0.5 });
    expect(state.shown).toBe(0);
    expect(state.total).toBeGreaterThan(100);
  });

  it("Step applies one event; To the end shows the same numbers as Python (143 iterations, 413 checks)", () => {
    const el = document.querySelector("planner-stepper") as PlannerStepperElement;
    click(el, "#step-btn");
    expect(el.getState().shown).toBe(1);
    click(el, "#end-btn");
    const text = (id: string) => el.shadowRoot!.getElementById(id)!.textContent;
    expect(text("c-iter")).toBe("143");
    expect(text("c-checks")).toBe("413");
    expect(text("c-nodes")).toBe("81");
    expect(text("outcome")).toContain("Found a path");
  });

  it("Break-it preset 'Goal bias 1.0' reconfigures and ends without a path", () => {
    const el = document.querySelector("planner-stepper") as PlannerStepperElement;
    click(el, '[data-preset-btn="greedy"]');
    expect(el.getState().config.goalBias).toBe(1);
    expect(el.shadowRoot!.getElementById("prompt")!.textContent).toContain("Predict");
    click(el, "#end-btn");
    expect(el.shadowRoot!.getElementById("outcome")!.textContent).toContain("No path");
  });

  it("Break-it preset 'Narrow passage' asks for a prediction, then says whether the path used the gap", () => {
    const el = document.querySelector("planner-stepper") as PlannerStepperElement;
    click(el, '[data-preset-btn="narrow_passage"]');
    const text = (id: string) => el.shadowRoot!.getElementById(id)!.textContent!;
    expect(text("prompt")).toContain("squeeze through the gap");
    expect(text("outcome")).not.toContain("Through the gap");    // no spoiler before the run ends
    click(el, "#end-btn");
    expect(text("outcome")).toContain("Through the gap: no");
    click(el, '[data-preset-btn="chapter05"]');
    click(el, "#end-btn");
    expect(text("outcome")).not.toContain("gap");                  // one disk: no gap line
  });

  it("data-* attributes configure it (planner, scene, seed, step, goal bias)", () => {
    const el = document.querySelector("planner-stepper") as PlannerStepperElement;
    el.setAttribute("data-preset", "chapter05");
    el.setAttribute("data-planner", "RRT*");
    el.setAttribute("data-scene", "narrow_passage");
    el.setAttribute("data-seed", "7");
    el.setAttribute("data-step", "9"); // clamped to the 3.0 maximum
    expect(el.getState().config).toMatchObject({ planner: "RRT*", scene: "narrow_passage", seed: 7, stepSize: 3 });
  });

  it("keyboard: Space on a focused button is that button's, shortcuts live on the picture (a11y W10)", () => {
    const el = document.querySelector("planner-stepper") as PlannerStepperElement;
    el.setAttribute("data-preset", "chapter05");
    const root = el.shadowRoot!;
    const reset = root.getElementById("reset-btn") as HTMLButtonElement;
    const space = new KeyboardEvent("keydown", { key: " ", bubbles: true, cancelable: true });
    reset.dispatchEvent(space);
    expect(space.defaultPrevented).toBe(false); // the button still gets its click
    expect(root.getElementById("play-btn")!.textContent).toBe("Play");

    const canvas = root.getElementById("canvas") as HTMLCanvasElement;
    expect(canvas.getAttribute("role")).toBe("img");
    expect(canvas.tabIndex).toBe(0);
    canvas.dispatchEvent(new KeyboardEvent("keydown", { key: "ArrowRight", bubbles: true, cancelable: true }));
    expect(el.getState().shown).toBe(1);
    expect(root.getElementById("play-btn")!.hasAttribute("aria-pressed")).toBe(false); // a11y W11
  });
});

describe("<planner-stepper> follows the page's colour scheme (a11y W6)", () => {
  it("sets data-dark from Material's slate scheme, so dark mode works outside Chromium too", async () => {
    await import("../widgets");
    document.body.setAttribute("data-md-color-scheme", "slate");
    document.body.innerHTML = `<planner-stepper data-preset="chapter05"></planner-stepper>`;
    const el = document.querySelector("planner-stepper") as HTMLElement;
    await new Promise((r) => setTimeout(r, 0));
    expect(el.hasAttribute("data-dark")).toBe(true);
    const css = el.shadowRoot!.querySelector("style")!.textContent!;
    expect(css).toContain(":host([data-dark])");
    expect(css).not.toContain(":host-context");
    document.body.removeAttribute("data-md-color-scheme");
  });
});
