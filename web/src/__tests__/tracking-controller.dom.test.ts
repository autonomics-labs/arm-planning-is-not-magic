// @vitest-environment jsdom
// <tracking-controller>: attributes, controls, readout and announcements (the simulation itself: tracking.test.ts).
import { afterAll, beforeAll, describe, expect, it, vi } from "vitest";
import { mockCanvas } from "./canvas-mock";
import type { TrackingControllerElement } from "../widgets/tracking-controller";

beforeAll(async () => {
  mockCanvas();
  await import("../widgets");
});

afterAll(() => {
  document.body.innerHTML = "";
  vi.useRealTimers();
});

function mount(attrs = ""): TrackingControllerElement {
  document.body.innerHTML = `<tracking-controller ${attrs}></tracking-controller>`;
  return document.querySelector("tracking-controller") as TrackingControllerElement;
}

const slide = (el: TrackingControllerElement, key: string, value: number) => {
  const input = el.shadowRoot!.getElementById(`${key}-slider`) as HTMLInputElement;
  input.value = String(value);
  input.dispatchEvent(new Event("input"));
};

describe("<tracking-controller>", () => {
  it("starts as demo 10 and prints its number and command", () => {
    const el = mount();
    const s = el.getState();
    expect(s.maxErrorDeg.toFixed(2)).toBe("0.03"); // docs/10: "to within 0.03°"
    expect(s.command).toBe("python demos/10_tracking_controller.py");
    expect(el.shadowRoot!.getElementById("readout")!.textContent).toContain("0.03°");
  });

  it("reads the demo's flags as attributes", () => {
    const el = mount('data-feedforward="false"');
    expect(el.getState().maxErrorDeg.toFixed(2)).toBe("0.56");
    expect(el.getState().command).toBe("python demos/10_tracking_controller.py --no-feedforward");
    el.setAttribute("data-feedforward", "true");
    el.setAttribute("data-latency", "0.03");
    expect(el.getState().maxErrorDeg.toFixed(2)).toBe("2.64");
    expect(el.getState().delayEstimateDeg.toFixed(2)).toBe("2.64"); // the exercise's estimate, exact here
    el.setAttribute("data-latency", "9"); // clamped to the slider's range
    expect(el.getState().latency).toBe(0.05);
  });

  it("sliders, the checkbox and the reset button rerun the simulation", () => {
    const el = mount();
    slide(el, "waypointDt", 0.2);
    expect(el.getState().maxErrorDeg.toFixed(2)).toBe("0.84");
    const ff = el.shadowRoot!.getElementById("ff") as HTMLInputElement;
    ff.checked = false;
    ff.dispatchEvent(new Event("change"));
    expect(el.getState().command).toBe("python demos/10_tracking_controller.py --no-feedforward --waypoint-dt 0.2");
    slide(el, "omega", 40);
    expect(el.getState().command).toBeNull(); // gains are not a flag of the demo
    expect(el.getState().kp).toBeCloseTo((2 / 1.1) * 1600, 9);
    el.shadowRoot!.getElementById("reset")!.dispatchEvent(new Event("click"));
    expect(el.getState().maxErrorDeg.toFixed(2)).toBe("0.03");
    expect(ff.checked).toBe(true);
  });

  it("is labelled, and announces only when the error changes band", () => {
    vi.useFakeTimers();
    const el = mount();
    const root = el.shadowRoot!;
    expect(root.querySelector('[role="region"]')!.getAttribute("aria-label")).toBeTruthy();
    root.querySelectorAll("canvas").forEach((c) => expect(c.getAttribute("role")).toBe("img"));
    root.querySelectorAll('input[type="range"]').forEach((i) => {
      expect(i.getAttribute("aria-label")).toBeTruthy();
      expect(i.getAttribute("aria-valuetext")).toBeTruthy();
    });
    expect(root.getElementById("latency-slider")!.getAttribute("aria-label")).toBe("Latency");
    expect(root.getElementById("latency-slider")!.getAttribute("aria-valuetext")).toBe("latency 0 ms");
    expect(root.getElementById("modelError-slider")!.getAttribute("aria-valuetext")).toBe("model error +10 %");
    expect(root.getElementById("waypointDt-slider")!.getAttribute("aria-valuetext")).toBe("a waypoint every 1 ms (all)");
    const live = root.getElementById("announce")!;
    slide(el, "latency", 0.005); // 0.03 deg -> 0.44 deg: a new band
    slide(el, "latency", 0.01); // same band
    vi.advanceTimersByTime(600);
    expect(live.textContent).toMatch(/^Maximum tracking error 0\.\d\d degrees$/);
    vi.useRealTimers();
  });
});
