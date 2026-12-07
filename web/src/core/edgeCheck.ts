/**
 * Discrete vs continuous-reference edge collision checking along a straight C-space segment.
 *
 * Powers the Chapter 04/05 `<edge-tunnel>` widget. The samples are `JointStateSpace.discretize()`'s, and the
 * bisection order is `_bisect_indices` from `planners/scratch.py`. One difference in what gets counted: the widget
 * checks the edge on its own, start sample included, while the planners' `_edge_free` skips the start (it is the
 * tree node the edge grows from, already known to be free). So for an edge whose start is free (any edge a planner
 * grows) the widget's bisection "checks to verdict" is one more than `_edge_free`'s `collision_checks`. (A blocked
 * start stops the widget after 1 check; the planners never meet that case. They have no sequential mode either.)
 * The golden fixture (`tools/export_fixtures.py`, `_edge_visit_order`) counts the same way as this file.
 */

import { Planar2LinkArm, Vec2 } from "./planar2link";

export type EdgeCheckOrder = "sequential" | "bisection";

export interface SampleCheck {
  q: Vec2;
  t: number;
  valid: boolean;
  checked: boolean;
}

export interface ContinuousSample {
  q: Vec2;
  t: number;
  valid: boolean;
}

export interface EdgeEvaluation {
  discreteValid: boolean;
  continuousValid: boolean;
  tunnelled: boolean;
  checksUsed: number;
  totalSamples: number;
  discreteHits: number;
  continuousHits: number;
  minClearance: number;
  edgeLength: number;
  discreteSamples: SampleCheck[];
  continuousSamples: ContinuousSample[];
}

/** Discretize segment `qStart -> qGoal` with spacing <= `edgeStep`, matching JointStateSpace.discretize. */
export function discretizeEdge(qStart: Vec2, qGoal: Vec2, edgeStep: number): { q: Vec2; t: number }[] {
  const dx = qGoal[0] - qStart[0];
  const dy = qGoal[1] - qStart[1];
  const dist = Math.sqrt(dx * dx + dy * dy);
  if (dist === 0) return [{ q: [qStart[0], qStart[1]], t: 0 }];
  const safeStep = Math.max(1e-4, edgeStep);
  const steps = Math.ceil(dist / safeStep);
  const out: { q: Vec2; t: number }[] = [];
  for (let i = 0; i <= steps; i++) {
    const t = i / steps;
    const oneMinus = 1.0 - t;
    out.push({
      q: [oneMinus * qStart[0] + t * qGoal[0], oneMinus * qStart[1] + t * qGoal[1]],
      t,
    });
  }
  return out;
}

/** Sample indices in visit order: sequential (0..N-1), or both endpoints and then midpoint-first bisection. */
export function edgeCheckIndices(length: number, order: EdgeCheckOrder): number[] {
  if (length <= 0) return [];
  if (order === "sequential") {
    return Array.from({ length }, (_, i) => i);
  }
  if (length === 1) return [0];
  const indices = [0, length - 1];
  const queue: [number, number][] = [[1, length - 2]];
  for (let head = 0; head < queue.length; head++) {
    const [a, b] = queue[head];
    if (a > b) continue;
    const mid = (a + b) >> 1;
    indices.push(mid);
    if (a < mid) queue.push([a, mid - 1]);
    if (mid < b) queue.push([mid + 1, b]);
  }
  return indices;
}

/**
 * Evaluate a straight C-space segment using `edgeStep` discrete sampling and compare it
 * against a high-resolution reference sweep (`fineStep`).
 */
export function evaluateEdgeTunnelling(
  arm: Planar2LinkArm,
  qStart: Vec2,
  qGoal: Vec2,
  edgeStep: number,
  order: EdgeCheckOrder = "sequential",
  fineStep = 0.008,
): EdgeEvaluation {
  const dx = qGoal[0] - qStart[0];
  const dy = qGoal[1] - qStart[1];
  const edgeLength = Math.sqrt(dx * dx + dy * dy);

  const rawDiscrete = discretizeEdge(qStart, qGoal, edgeStep);
  const visitOrder = edgeCheckIndices(rawDiscrete.length, order);
  const checkedFlags = new Uint8Array(rawDiscrete.length);

  let discreteValid = true;
  let checksUsed = 0;
  for (const idx of visitOrder) {
    checkedFlags[idx] = 1;
    checksUsed += 1;
    if (arm.inCollision(rawDiscrete[idx].q)) {
      discreteValid = false;
      break;
    }
  }

  let discreteHits = 0;
  const discreteSamples: SampleCheck[] = rawDiscrete.map((pt, idx) => {
    const valid = !arm.inCollision(pt.q);
    if (!valid) discreteHits += 1;
    return {
      q: pt.q,
      t: pt.t,
      valid,
      checked: checkedFlags[idx] === 1,
    };
  });

  const rawContinuous = discretizeEdge(qStart, qGoal, fineStep);
  let continuousHits = 0;
  let minClearance = Infinity;
  const continuousSamples: ContinuousSample[] = rawContinuous.map((pt) => {
    const clr = arm.minClearance(pt.q);
    if (clr < minClearance) minClearance = clr;
    const valid = clr > 0;
    if (!valid) continuousHits += 1;
    return { q: pt.q, t: pt.t, valid };
  });

  const continuousValid = continuousHits === 0;
  return {
    discreteValid,
    continuousValid,
    tunnelled: discreteValid && !continuousValid,
    checksUsed,
    totalSamples: rawDiscrete.length,
    discreteHits,
    continuousHits,
    minClearance,
    edgeLength,
    discreteSamples,
    continuousSamples,
  };
}
