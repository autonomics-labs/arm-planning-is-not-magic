/**
 * 2D drawing helpers shared by the canvas widgets (cspace-twin, edge-tunnel, path-smoothing, planner-stepper).
 * They only draw: each caller sets lineCap / lineJoin itself where it wants them, as before.
 */
import type { ArmPose, CSpaceGrid, Vec2 } from "../core/planar2link";

/** A square plot of [-lim, lim]² on `canvas`, y up: metres for a workspace, radians (lim = π) for a C-space. */
export interface SquareView {
  canvas: HTMLCanvasElement;
  /** Plot coordinates to canvas pixels. */
  toPx(x: number, y: number): Vec2;
  /** A plot length (e.g. a radius) in canvas pixels. */
  scale(r: number): number;
  /** Where a pointer event is, in plot coordinates (the canvas may be shown at another CSS size). */
  fromEvent(e: PointerEvent): Vec2;
}

export function squareView(canvas: HTMLCanvasElement, lim: number): SquareView {
  return {
    canvas,
    toPx: (x, y) => [((x + lim) / (2 * lim)) * canvas.width, ((lim - y) / (2 * lim)) * canvas.height],
    scale: (r) => (r / (2 * lim)) * canvas.width,
    fromEvent: (e) => {
      const rect = canvas.getBoundingClientRect();
      const nx = (e.clientX - rect.left) / Math.max(1, rect.width);
      const ny = (e.clientY - rect.top) / Math.max(1, rect.height);
      return [-lim + nx * 2 * lim, lim - ny * 2 * lim];
    },
  };
}

/** Clear the canvas, then fill it with `bg` if given. */
export function clearCanvas(ctx: CanvasRenderingContext2D, bg?: string): void {
  const { width, height } = ctx.canvas;
  ctx.clearRect(0, 0, width, height);
  if (!bg) return;
  ctx.fillStyle = bg;
  ctx.fillRect(0, 0, width, height);
}

/** A full-width vertical line at x and a full-height horizontal one at y, as one path in the current stroke style. */
export function crosshair(ctx: CanvasRenderingContext2D, view: SquareView, x: number, y: number): void {
  const [px, py] = view.toPx(x, y);
  ctx.beginPath();
  ctx.moveTo(px, 0);
  ctx.lineTo(px, view.canvas.height);
  ctx.moveTo(0, py);
  ctx.lineTo(view.canvas.width, py);
  ctx.stroke();
}

/** Thin grid lines at x = t and y = t for every tick t. */
export function drawGrid(ctx: CanvasRenderingContext2D, view: SquareView, ticks: readonly number[], color: string): void {
  ctx.strokeStyle = color;
  ctx.lineWidth = 1;
  for (const t of ticks) crosshair(ctx, view, t, t);
}

/** A filled circle (pixels), outlined when `stroke` is given. */
export function disk(
  ctx: CanvasRenderingContext2D, x: number, y: number, r: number, fill: string, stroke?: string, lineWidth = 2,
): void {
  ctx.beginPath();
  ctx.arc(x, y, r, 0, 2 * Math.PI);
  ctx.fillStyle = fill;
  ctx.fill();
  if (!stroke) return;
  ctx.lineWidth = lineWidth;
  ctx.strokeStyle = stroke;
  ctx.stroke();
}

/** An ✕ of half-size `s` at (x, y), in the current stroke style. */
export function cross(ctx: CanvasRenderingContext2D, x: number, y: number, s: number): void {
  ctx.beginPath();
  ctx.moveTo(x - s, y - s);
  ctx.lineTo(x + s, y + s);
  ctx.moveTo(x + s, y - s);
  ctx.lineTo(x - s, y + s);
  ctx.stroke();
}

/** The dashed ring that shows what the arrow keys move. */
export function focusRing(ctx: CanvasRenderingContext2D, x: number, y: number, r: number, color: string): void {
  ctx.save();
  ctx.setLineDash([4, 3]);
  ctx.lineWidth = 2;
  ctx.strokeStyle = color;
  ctx.beginPath();
  ctx.arc(x, y, r, 0, 2 * Math.PI);
  ctx.stroke();
  ctx.restore();
}

/** Stroke the polyline through `pts` (pixels) in the current stroke style: an arm, a path, an edge. */
export function polyline(ctx: CanvasRenderingContext2D, pts: readonly Vec2[]): void {
  ctx.beginPath();
  pts.forEach(([x, y], i) => (i ? ctx.lineTo(x, y) : ctx.moveTo(x, y)));
  ctx.stroke();
}

/** Base, elbow and tip of an arm pose in canvas pixels, ready for polyline(). */
export function armPx(view: SquareView, pose: ArmPose): Vec2[] {
  return [view.toPx(...pose.base), view.toPx(...pose.elbow), view.toPx(...pose.ee)];
}

/** A styled polyline (pixels) that leaves the context as it found it. `round`: round caps and joins. */
export function strokePath(
  ctx: CanvasRenderingContext2D, pts: readonly Vec2[], color: string, width: number, dash: number[] = [], round = false,
): void {
  if (pts.length < 2) return;
  ctx.save();
  ctx.strokeStyle = color;
  ctx.lineWidth = width;
  if (round) {
    ctx.lineCap = "round";
    ctx.lineJoin = "round";
  }
  ctx.setLineDash(dash);
  polyline(ctx, pts);
  ctx.restore();
}

/** `rgb(r, g, b)` / `rgba(r, g, b, a)` as bytes (alpha 0–255). */
function rgbaBytes(css: string): [number, number, number, number] {
  const [r = 0, g = 0, b = 0, a = 1] = (css.match(/[\d.]+/g) ?? []).map(Number);
  return [r, g, b, Math.round(a * 255)];
}

/**
 * The C-obstacles of `grid` as a bitmap, one pixel per cell, in `fill` (an `rgba()` colour, the widget's `--w-cobs`
 * so it follows dark mode). Grid row 0 is θ₂ = -π, so rows are flipped to put +θ₂ at the top. Pass `bitmap` to
 * repaint a canvas you keep; draw it scaled onto the plot with drawImage.
 */
export function cObstacleBitmap(
  grid: CSpaceGrid,
  fill: string,
  bitmap: HTMLCanvasElement = document.createElement("canvas"),
): HTMLCanvasElement {
  const n = grid.n;
  if (bitmap.width !== n) bitmap.width = n;
  if (bitmap.height !== n) bitmap.height = n;
  const ctx = bitmap.getContext("2d");
  if (!ctx) return bitmap;
  const image = ctx.createImageData(n, n);
  const rgba = rgbaBytes(fill);
  for (let row = 0; row < n; row++) {
    for (let col = 0; col < n; col++) {
      if (grid.occupied[row * n + col]) image.data.set(rgba, ((n - 1 - row) * n + col) * 4);
    }
  }
  ctx.putImageData(image, 0, 0);
  return bitmap;
}
