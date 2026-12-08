// @vitest-environment jsdom
// Moving <ur5-viewer> (disconnect + connect in one task) must build one 3D scene, not two, and removing it
// must dispose everything it built. jsdom has no WebGL, so the renderer is a counting stand-in.
import { describe, expect, it, vi } from "vitest";

const h = vi.hoisted(() => ({ created: 0, disposed: 0, observing: 0 }));

vi.mock("three", async (importOriginal) => {
  const real = await importOriginal<typeof import("three")>();
  class CountingRenderer {
    constructor() {
      h.created++;
    }
    setPixelRatio(): void {}
    setSize(): void {}
    render(): void {}
    dispose(): void {
      h.disposed++;
    }
    forceContextLoss(): void {}
  }
  return { ...real, WebGLRenderer: CountingRenderer };
});

describe("<ur5-viewer> re-connect", () => {
  it("builds one scene when moved and leaves nothing live when removed", async () => {
    vi.stubGlobal(
      "ResizeObserver",
      class {
        observe(): void {
          h.observing++;
        }
        disconnect(): void {
          h.observing--;
        }
      },
    );
    vi.stubGlobal("requestAnimationFrame", (f: FrameRequestCallback) => setTimeout(() => f(0), 0));
    vi.stubGlobal("cancelAnimationFrame", (id: number) => clearTimeout(id));
    const { registerUr5Viewer } = await import("../widgets/ur5-viewer");
    registerUr5Viewer();

    const first = document.createElement("div");
    const second = document.createElement("div");
    document.body.append(first, second);
    const el = document.createElement("ur5-viewer");
    el.dataset.preset = "chapter02";
    first.appendChild(el); // connect: mount 1 starts loading the 3D chunk
    second.appendChild(el); // move: disconnect + connect, mount 2 starts; mount 1 must give up

    await vi.waitFor(() => expect(h.created).toBeGreaterThan(0), { timeout: 5000 });
    await new Promise((resolve) => setTimeout(resolve, 50)); // let a second (wrong) mount finish, if any
    expect(h.created - h.disposed).toBe(1);
    expect(h.observing).toBe(1);
    // #160: each angle is spoken by its slider's aria-valuetext, so the <output> showing it is hidden from screen
    // readers (an <output> is a live region of its own).
    const outputs = [...el.shadowRoot!.querySelectorAll("output")];
    expect(outputs.length).toBe(6);
    expect(outputs.every((o) => o.getAttribute("aria-hidden") === "true")).toBe(true);

    el.remove();
    expect(h.created - h.disposed).toBe(0);
    expect(h.observing).toBe(0);
    vi.unstubAllGlobals();
  });
});
