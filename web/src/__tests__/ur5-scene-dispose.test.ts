// @vitest-environment jsdom
// A disposed 3D scene must free what it built (materials, primitive geometries, the WebGL context) and must
// not share a material with other scenes: three.js hangs a per-renderer listener on every material it draws,
// so a shared material would keep each disposed renderer reachable. jsdom has no WebGL, hence the stand-in.
import { BufferGeometry, Material } from "three";
import { afterEach, describe, expect, it, vi } from "vitest";

const h = vi.hoisted(() => ({ contextsLost: 0 }));

vi.mock("three", async (importOriginal) => {
  const real = await importOriginal<typeof import("three")>();
  class CountingRenderer {
    setPixelRatio(): void {}
    setSize(): void {}
    render(): void {}
    dispose(): void {}
    forceContextLoss(): void {
      h.contextsLost++;
    }
  }
  return { ...real, WebGLRenderer: CountingRenderer };
});

afterEach(() => {
  vi.restoreAllMocks();
  vi.unstubAllGlobals();
});

describe("ur5-scene dispose()", () => {
  it("frees this scene's materials, primitive geometries and WebGL context, and nothing of another scene", async () => {
    vi.stubGlobal("ResizeObserver", class { observe(): void {} disconnect(): void {} });
    vi.stubGlobal("requestAnimationFrame", () => 0);
    vi.stubGlobal("cancelAnimationFrame", () => {});
    vi.stubGlobal("fetch", () => Promise.reject(new Error("no network in tests"))); // arms keep their primitives
    const { createUr5Scene } = await import("../widgets/ur5-scene");
    const branches = [[0, -1, 1, 0, 0, 0], [0.5, -1, 1, 0, 0, 0]];
    const first = createUr5Scene(document.createElement("canvas"), null, branches);
    const second = createUr5Scene(document.createElement("canvas"), null, branches);

    const materialDispose = vi.spyOn(Material.prototype, "dispose");
    const geometryDispose = vi.spyOn(BufferGeometry.prototype, "dispose");
    first.dispose();

    expect(h.contextsLost).toBe(1);
    // grey (mesh) material + the arm's primitive material + one material per ghost
    expect(materialDispose.mock.calls.length).toBeGreaterThanOrEqual(2 + branches.length);
    expect(geometryDispose).toHaveBeenCalled();
    const freed = new Set(materialDispose.mock.contexts);

    materialDispose.mockClear();
    second.dispose();
    expect(h.contextsLost).toBe(2);
    // The second scene frees its own materials: none of them was already freed with the first scene.
    expect(materialDispose.mock.contexts.some((m) => freed.has(m))).toBe(false);
  });
});
