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

/** Where a C-obstacle crosses the square's edges: runs of grid indices along each pair of opposite edges. */
export interface WrapRuns {
  /** Rows (θ₂ indices) occupied at both θ₁ = -π and θ₁ = +π, as [first, last]. */
  theta1: [number, number][];
  /** Columns (θ₁ indices) occupied at both θ₂ = -π and θ₂ = +π. */
  theta2: [number, number][];
}

function runsOf(flags: (i: number) => boolean, n: number): [number, number][] {
  const runs: [number, number][] = [];
  for (let i = 0; i < n; i++) {
    if (!flags(i)) continue;
    const first = i;
    while (i + 1 < n && flags(i + 1)) i++;
    runs.push([first, i]);
  }
  return runs;
}

/** The grid includes both -π and +π, the same angle, so an edge cell is occupied exactly when its twin is. */
export function wrapRuns(grid: CSpaceGrid): WrapRuns {
  const { n, occupied } = grid;
  const at = (row: number, col: number) => occupied[row * n + col] === 1;
  return {
    theta1: runsOf((row) => at(row, 0) && at(row, n - 1), n),
    theta2: runsOf((col) => at(0, col) && at(n - 1, col), n),
  };
}

/**
 * Matching arrowheads on opposite edges where a C-obstacle band runs off one edge and continues on the other: the
 * joints turn freely, so θ = -π and θ = +π are the same angle (a torus, chapter 01). They point the way the band goes
 * on (off the right edge, back in at the left), as in the course figures. `fill` is the widget's C-obstacle colour; the
 * arrowheads use it opaque.
 */
export function wrapMarkers(ctx: CanvasRenderingContext2D, view: SquareView, grid: CSpaceGrid, fill: string): void {
  const { theta1, theta2 } = wrapRuns(grid);
  if (!theta1.length && !theta2.length) return;
  const [r, g, b] = rgbaBytes(fill);
  const step = (grid.max - grid.min) / (grid.n - 1);
  const mid = ([first, last]: [number, number]) => grid.min + step * (first + last) / 2;
  const s = Math.max(5, view.canvas.width / 60);
  const { width: W, height: H } = view.canvas;
  const triangle = (points: Vec2[]) => {
    ctx.beginPath();
    ctx.moveTo(...points[0]);
    for (const p of points.slice(1)) ctx.lineTo(...p);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();
  };
  ctx.save();
  ctx.fillStyle = `rgb(${r}, ${g}, ${b})`;
  ctx.strokeStyle = "rgba(255, 255, 255, 0.9)";
  ctx.lineWidth = 1;
  for (const run of theta1) {   // pointing +θ₁: leaving at the right edge, coming back in at the left
    const y = view.toPx(0, mid(run))[1];
    triangle([[0, y - s], [s, y], [0, y + s]]);
    triangle([[W - s, y - s], [W, y], [W - s, y + s]]);
  }
  for (const run of theta2) {   // pointing +θ₂ (up): leaving at the top, coming back in at the bottom
    const x = view.toPx(mid(run), 0)[0];
    triangle([[x - s, H], [x, H - s], [x + s, H]]);
    triangle([[x - s, s], [x, 0], [x + s, s]]);
  }
  ctx.restore();
}

export interface Canvas2d {
  ctx: CanvasRenderingContext2D;
  w: number;
  h: number;
}

/** Size `canvas` for high-DPI screens (capped at `maxDpr`), clear it, and return the scaled 2D context. */
export function hiDpi2d(
  canvas: HTMLCanvasElement, defaultHeight: number, defaultWidth = 300, maxDpr = 2,
): Canvas2d | null {
  const ctx = canvas.getContext("2d");
  if (!ctx) return null;
  const dpr = typeof window !== "undefined" ? Math.min(window.devicePixelRatio || 1, maxDpr) : 1;
  const w = canvas.clientWidth || defaultWidth;
  const h = canvas.clientHeight || defaultHeight;
  canvas.width = Math.round(w * dpr);
  canvas.height = Math.round(h * dpr);
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, w, h);
  return { ctx, w, h };
}

export interface LineSeries {
  xs: ArrayLike<number>;
  ys: ArrayLike<number>;
  color: string;
  width?: number; // 0: markers only, no line
  dash?: number[];
  markers?: number; // radius in px of a dot drawn at every point
}

export interface LinePlotOptions {
  xRange: [number, number];
  yRange: [number, number];
  gridColor: string;
  textColor: string;
  series: LineSeries[];
  yStep?: number;
  xStep?: number;
  xLabel?: string;
  yLabel?: string;
  defaultHeight?: number;
  defaultWidth?: number;
  pad?: { l: number; r: number; t: number; b: number };
  font?: string;
}

/** Where a plot put its data: draw markers or a cursor on top with the same mapping. */
export interface PlotFrame {
  ctx: CanvasRenderingContext2D;
  X(x: number): number;
  Y(y: number): number;
}

/** Minimal 2D line plot with horizontal grid lines, tick labels, optional corner axis labels and clipped series. */
export function linePlot(canvas: HTMLCanvasElement, opts: LinePlotOptions): PlotFrame | null {
  const g = hiDpi2d(canvas, opts.defaultHeight ?? 190, opts.defaultWidth ?? 300);
  if (!g) return null;
  const { ctx, w, h } = g;
  const { xRange, yRange, pad = { l: 34, r: 8, t: 6, b: 22 } } = opts;
  const X = (x: number) => pad.l + ((x - xRange[0]) / (xRange[1] - xRange[0])) * (w - pad.l - pad.r);
  const Y = (y: number) => h - pad.b - ((y - yRange[0]) / (yRange[1] - yRange[0])) * (h - pad.t - pad.b);

  ctx.strokeStyle = opts.gridColor;
  ctx.fillStyle = opts.textColor;
  ctx.font = opts.font ?? "10px system-ui, sans-serif";
  ctx.lineWidth = 1;

  if (opts.yStep !== undefined) {
    const digits = Math.max(0, -Math.floor(Math.log10(opts.yStep) + 1e-9));
    for (let i = 0; i <= Math.round((yRange[1] - yRange[0]) / opts.yStep); i++) {
      const y = yRange[0] + i * opts.yStep;
      ctx.beginPath();
      ctx.moveTo(pad.l, Y(y));
      ctx.lineTo(w - pad.r, Y(y));
      ctx.stroke();
      ctx.fillText(y.toFixed(digits), 4, Y(y) + 4);
    }
  } else {
    for (let k = 0; k <= 4; k++) {
      const y = yRange[0] + ((yRange[1] - yRange[0]) * k) / 4;
      ctx.beginPath();
      ctx.moveTo(pad.l, Y(y));
      ctx.lineTo(w - pad.r, Y(y));
      ctx.stroke();
      ctx.fillText(y.toFixed(1), 2, Y(y) + 3);
    }
  }

  if (opts.xStep !== undefined) {
    for (let x = xRange[0]; x <= xRange[1]; x += opts.xStep) ctx.fillText(String(x), X(x) - 6, h - 6);
  } else {
    for (let k = 0; k <= 4; k++) {
      const x = xRange[0] + ((xRange[1] - xRange[0]) * k) / 4;
      ctx.fillText(x.toFixed(x < 10 ? 1 : 0), X(x) - 6, h - 6);
    }
  }

  if (opts.xLabel) ctx.fillText(opts.xLabel, w - pad.r - ctx.measureText(opts.xLabel).width - 2, h - pad.b - 4);
  if (opts.yLabel) ctx.fillText(opts.yLabel, pad.l + 4, pad.t + 10);

  ctx.save();
  ctx.beginPath();
  ctx.rect(pad.l, pad.t, w - pad.l - pad.r, h - pad.t - pad.b);
  ctx.clip();
  for (const s of opts.series) {
    ctx.strokeStyle = s.color;
    ctx.lineWidth = s.width ?? 1.5;
    ctx.setLineDash(s.dash ?? []);
    ctx.beginPath();
    for (let i = 0; i < s.ys.length; i++) {
      const x = X(s.xs[i]), y = Y(s.ys[i]);
      if (i === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    }
    if (s.width !== 0) ctx.stroke();
    if (s.markers) {
      ctx.fillStyle = s.color;
      for (let i = 0; i < s.ys.length; i++) {
        ctx.beginPath();
        ctx.arc(X(s.xs[i]), Y(s.ys[i]), s.markers, 0, 2 * Math.PI);
        ctx.fill();
      }
    }
  }
  ctx.restore();
  return { ctx, X, Y };
}
