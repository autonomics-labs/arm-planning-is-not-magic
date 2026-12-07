import { vi } from "vitest";

const noop = () => {};

/**
 * A 2D context where every method is a no-op (the widgets draw a lot; the tests only care about behaviour). A Proxy,
 * so a widget that starts calling a new canvas method doesn't break every test that renders it.
 */
export const mockCtx = new Proxy(
  {
    createImageData: (w: number, h: number) => ({ width: w, height: h, data: new Uint8ClampedArray(w * h * 4) }),
    measureText: () => ({ width: 10 }),
  } as Record<string, unknown>,
  { get: (target, key: string) => (key in target ? target[key] : noop), set: () => true },
);

/** Make every canvas return `mockCtx` (jsdom has no 2D context). Undo with vi.restoreAllMocks(). */
export function mockCanvas(): void {
  vi.spyOn(HTMLCanvasElement.prototype, "getContext").mockImplementation(() => mockCtx as never);
}
