// @vitest-environment jsdom
import { describe, expect, it, vi } from "vitest";
import { DEFAULT_CHAPTER01_OBSTACLES, Planar2LinkArm, type CSpaceGrid } from "../core/planar2link";
import { squareView, wrapMarkers, wrapRuns } from "../widgets/canvas-kit";

function grid(n: number, cells: [number, number][]): CSpaceGrid {
  const occupied = new Uint8Array(n * n);
  for (const [row, col] of cells) occupied[row * n + col] = 1;
  return { n, min: -Math.PI, max: Math.PI, occupied };
}

describe("wrap markers: a C-obstacle band that leaves one edge of [-π, π]² comes back on the opposite edge", () => {
  it("finds the runs where both opposite edge cells are occupied, and only those", () => {
    // Rows 2-3 cross θ₁ = ±π; column 5 touches the top edge but not the bottom one, so it doesn't wrap.
    const g = grid(8, [[2, 0], [2, 7], [3, 0], [3, 7], [7, 5]]);
    expect(wrapRuns(g)).toEqual({ theta1: [[2, 3]], theta2: [] });
    expect(wrapRuns(grid(8, [[0, 4], [7, 4], [0, 5], [7, 5]]))).toEqual({ theta1: [], theta2: [[4, 5]] });
  });

  it("marks chapter 01's scene as the figure does: bands across θ₂ = ±π and one across θ₁ = ±π", () => {
    const runs = wrapRuns(new Planar2LinkArm(1.0, 0.8, DEFAULT_CHAPTER01_OBSTACLES).cspaceGrid(180));
    expect(runs.theta2.length).toBe(2);   // the two tall bands
    expect(runs.theta1.length).toBe(1);   // the corner patch: the right-hand band, continued
  });

  it("draws a matching pair of arrowheads per run, and nothing for a grid that doesn't wrap", () => {
    const canvas = document.createElement("canvas");
    canvas.width = canvas.height = 300;
    const fill = vi.fn();
    const ctx = {
      save() {}, restore() {}, beginPath() {}, moveTo() {}, lineTo() {}, closePath() {}, stroke() {}, fill,
      canvas, fillStyle: "", strokeStyle: "", lineWidth: 1,
    } as unknown as CanvasRenderingContext2D;
    const view = squareView(canvas, Math.PI);
    wrapMarkers(ctx, view, grid(8, [[2, 0], [2, 7]]), "rgba(213, 94, 0, 0.45)");
    expect(fill).toHaveBeenCalledTimes(2);
    expect(ctx.fillStyle).toBe("rgb(213, 94, 0)");   // the obstacle colour, opaque
    fill.mockClear();
    wrapMarkers(ctx, view, grid(8, [[2, 3]]), "rgba(213, 94, 0, 0.45)");
    expect(fill).not.toHaveBeenCalled();
  });
});
