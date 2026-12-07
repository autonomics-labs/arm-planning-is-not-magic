/**
 * From-scratch sampling-based motion planners (RRT, RRT-Connect, RRT*, Lazy PRM)
 * matching `planners/scratch.py` line-for-line for parity with Python fixtures.
 */

import { Planar2LinkArm, Vec2 } from "./planar2link";
import { Rng, mulberry32, uniform } from "./prng";

export type PlannerName = "RRT" | "RRT-Connect" | "RRT*" | "PRM";

export type PlannerEvent =
  | { kind: "sample"; q: Vec2; iteration: number }
  | { kind: "extend"; qFrom: Vec2; qTo: Vec2; tree: "start" | "goal" | "roadmap" }
  | { kind: "rewire"; qChild: Vec2; qOldParent: Vec2; qNewParent: Vec2 }
  | { kind: "connect"; qFrom: Vec2; qTo: Vec2 };

export interface PlannerStats {
  iterations: number;
  collisionChecks: number;
  nodes: number;
  pathLength: number;
}

export interface PlanResult {
  path: Vec2[] | null;
  stats: PlannerStats;
  events: PlannerEvent[];
}

export type PlannerEventCallback = (event: PlannerEvent, stats: Readonly<PlannerStats>) => void;

export interface PlannerOptions {
  stepSize?: number;
  edgeStep?: number;
  goalBias?: number;
  maxIters?: number;
  seed?: number;
  rewireRadius?: number;
  refineIters?: number;
  nSamples?: number;
  kNeighbors?: number;
  maxConnectDist?: number;
  recordEvents?: boolean;
  onEvent?: PlannerEventCallback;
}

export class PlanarStateSpace {
  readonly arm: Planar2LinkArm;
  readonly lower: Vec2 = [-Math.PI, -Math.PI];
  readonly upper: Vec2 = [Math.PI, Math.PI];

  constructor(arm: Planar2LinkArm) {
    this.arm = arm;
  }

  sampleUniform(rng: Rng): Vec2 {
    return [uniform(rng, this.lower[0], this.upper[0]), uniform(rng, this.lower[1], this.upper[1])];
  }

  distance(q1: Vec2, q2: Vec2): number {
    const dx = q2[0] - q1[0];
    const dy = q2[1] - q1[1];
    return Math.sqrt(dx * dx + dy * dy);
  }

  interpolate(q1: Vec2, q2: Vec2, alpha: number): Vec2 {
    const oneMinus = 1.0 - alpha;
    return [oneMinus * q1[0] + alpha * q2[0], oneMinus * q1[1] + alpha * q2[1]];
  }

  discretize(q1: Vec2, q2: Vec2, edgeStep: number): Vec2[] {
    const d = this.distance(q1, q2);
    if (d === 0) return [[q1[0], q1[1]]];
    const steps = Math.ceil(d / edgeStep);
    const pts: Vec2[] = [];
    for (let i = 0; i <= steps; i++) {
      const alpha = i / steps;
      pts.push([q1[0] + alpha * (q2[0] - q1[0]), q1[1] + alpha * (q2[1] - q1[1])]);
    }
    return pts;
  }

  isValid(q: Vec2): boolean {
    if (
      q[0] < this.lower[0] ||
      q[0] > this.upper[0] ||
      q[1] < this.lower[1] ||
      q[1] > this.upper[1]
    ) {
      return false;
    }
    return !this.arm.inCollision(q);
  }
}

export function computePathLength(path: Vec2[] | null): number {
  if (!path || path.length < 2) return 0;
  let total = 0;
  for (let i = 0; i < path.length - 1; i++) {
    total += Math.hypot(path[i + 1][0] - path[i][0], path[i + 1][1] - path[i][1]);
  }
  return total;
}

class SearchTree {
  nodes: Vec2[] = [];
  parents: number[] = [];
  costs: number[] = [];

  static rootedAt(qRoot: Vec2): SearchTree {
    const t = new SearchTree();
    t.nodes.push([qRoot[0], qRoot[1]]);
    t.parents.push(-1);
    t.costs.push(0);
    return t;
  }

  add(q: Vec2, parent: number, edgeCost: number): number {
    const idx = this.nodes.length;
    this.nodes.push([q[0], q[1]]);
    this.parents.push(parent);
    this.costs.push(this.costs[parent] + edgeCost);
    return idx;
  }

  nearest(q: Vec2): number {
    let bestIdx = 0;
    let bestD = Infinity;
    for (let i = 0; i < this.nodes.length; i++) {
      const d = Math.hypot(this.nodes[i][0] - q[0], this.nodes[i][1] - q[1]);
      if (d < bestD) {
        bestD = d;
        bestIdx = i;
      }
    }
    return bestIdx;
  }

  near(q: Vec2, radius: number, maxNeighbors = 5): number[] {
    const hits: { idx: number; d: number }[] = [];
    for (let i = 0; i < this.nodes.length; i++) {
      const d = Math.hypot(this.nodes[i][0] - q[0], this.nodes[i][1] - q[1]);
      if (d <= radius) hits.push({ idx: i, d });
    }
    if (hits.length > maxNeighbors) {
      hits.sort((a, b) => a.d - b.d);
      hits.length = maxNeighbors;
    }
    return hits.map((h) => h.idx);
  }

  rewire(idx: number, newParent: number, edgeCost: number): void {
    const delta = this.costs[newParent] + edgeCost - this.costs[idx];
    this.parents[idx] = newParent;
    const stack = [idx];
    while (stack.length > 0) {
      const cur = stack.pop()!;
      this.costs[cur] += delta;
      for (let child = 0; child < this.parents.length; child++) {
        if (this.parents[child] === cur) stack.push(child);
      }
    }
  }

  pathTo(idx: number): Vec2[] {
    const out: Vec2[] = [];
    let cur = idx;
    while (cur !== -1) {
      const n = this.nodes[cur];
      out.push([n[0], n[1]]);
      cur = this.parents[cur];
    }
    out.reverse();
    return out;
  }
}

function spaceExtent(space: PlanarStateSpace): number {
  return Math.hypot(space.upper[0] - space.lower[0], space.upper[1] - space.lower[1]);
}

function defaultStepSize(space: PlanarStateSpace): number {
  return Math.min(2.5, Math.max(0.2, 0.15 * spaceExtent(space)));
}

function bisectIndices(lo: number, hi: number): number[] {
  const order: number[] = [];
  const queue: [number, number][] = [[lo, hi]];
  for (let head = 0; head < queue.length; head++) {
    const [a, b] = queue[head];
    if (a > b) continue;
    const mid = (a + b) >> 1;
    order.push(mid);
    if (a < mid) queue.push([a, mid - 1]);
    if (mid < b) queue.push([mid + 1, b]);
  }
  return order;
}

function checkValid(space: PlanarStateSpace, q: Vec2, stats: PlannerStats): boolean {
  stats.collisionChecks += 1;
  return space.isValid(q);
}

function edgeFree(
  space: PlanarStateSpace,
  qFrom: Vec2,
  qTo: Vec2,
  edgeStep: number,
  stats: PlannerStats,
): boolean {
  const pts = space.discretize(qFrom, qTo, edgeStep);
  if (pts.length <= 1) return true;
  if (!checkValid(space, pts[pts.length - 1], stats)) return false;
  for (const idx of bisectIndices(1, pts.length - 2)) {
    if (!checkValid(space, pts[idx], stats)) return false;
  }
  return true;
}

function steer(space: PlanarStateSpace, qNear: Vec2, qRand: Vec2, stepSize: number): Vec2 {
  const dist = space.distance(qNear, qRand);
  if (dist <= stepSize) return [qRand[0], qRand[1]];
  return space.interpolate(qNear, qRand, stepSize / dist);
}

function emit(
  events: PlannerEvent[] | null,
  ev: PlannerEvent,
  stats?: Readonly<PlannerStats>,
  onEvent?: PlannerEventCallback,
): void {
  if (events) events.push(ev);
  if (onEvent && stats) onEvent(ev, { ...stats });
}

function allClose(a: Vec2, b: Vec2, atol = 1e-8, rtol = 1e-5): boolean {
  return (
    Math.abs(a[0] - b[0]) <= atol + rtol * Math.abs(b[0]) &&
    Math.abs(a[1] - b[1]) <= atol + rtol * Math.abs(b[1])
  );
}

export function rrt(
  space: PlanarStateSpace,
  qStart: Vec2,
  qGoal: Vec2,
  options: PlannerOptions = {},
): PlanResult {
  const step = options.stepSize ?? defaultStepSize(space);
  const edgeStep = options.edgeStep ?? 0.1;
  const goalBias = options.goalBias ?? 0.2;
  const maxIters = options.maxIters ?? 8000;
  const rng = mulberry32(options.seed ?? 1);
  const events: PlannerEvent[] | null = options.recordEvents === false ? null : [];
  const stats: PlannerStats = { iterations: 0, collisionChecks: 0, nodes: 0, pathLength: 0 };

  if (!checkValid(space, qStart, stats) || !checkValid(space, qGoal, stats)) {
    return { path: null, stats, events: events ?? [] };
  }

  const tree = SearchTree.rootedAt(qStart);
  const d0 = space.distance(qStart, qGoal);
  if (d0 <= step && edgeFree(space, qStart, qGoal, edgeStep, stats)) {
    const gIdx = tree.add(qGoal, 0, d0);
    stats.nodes = tree.nodes.length;
    emit(events, { kind: "connect", qFrom: qStart, qTo: qGoal }, stats, options.onEvent);
    const path = tree.pathTo(gIdx);
    stats.pathLength = computePathLength(path);
    return { path, stats, events: events ?? [] };
  }

  for (let it = 1; it <= maxIters; it++) {
    stats.iterations = it;
    stats.nodes = tree.nodes.length;
    const qRand: Vec2 = rng() < goalBias ? [qGoal[0], qGoal[1]] : space.sampleUniform(rng);
    emit(events, { kind: "sample", q: qRand, iteration: it }, stats, options.onEvent);

    const nearIdx = tree.nearest(qRand);
    const qNear = tree.nodes[nearIdx];
    const qNew = steer(space, qNear, qRand, step);
    const segLen = space.distance(qNear, qNew);
    if (segLen <= 1e-9) continue;
    if (!edgeFree(space, qNear, qNew, edgeStep, stats)) continue;

    const newIdx = tree.add(qNew, nearIdx, segLen);
    stats.nodes = tree.nodes.length;
    emit(events, { kind: "extend", qFrom: qNear, qTo: qNew, tree: "start" }, stats, options.onEvent);

    const dGoal = space.distance(qNew, qGoal);
    if (dGoal <= step && edgeFree(space, qNew, qGoal, edgeStep, stats)) {
      const goalIdx = allClose(qNew, qGoal) ? newIdx : tree.add(qGoal, newIdx, dGoal);
      stats.nodes = tree.nodes.length;
      emit(events, { kind: "connect", qFrom: qNew, qTo: qGoal }, stats, options.onEvent);
      const path = tree.pathTo(goalIdx);
      stats.pathLength = computePathLength(path);
      return { path, stats, events: events ?? [] };
    }
  }

  stats.nodes = tree.nodes.length;
  return { path: null, stats, events: events ?? [] };
}

export function rrtConnect(
  space: PlanarStateSpace,
  qStart: Vec2,
  qGoal: Vec2,
  options: PlannerOptions = {},
): PlanResult {
  const step = options.stepSize ?? defaultStepSize(space);
  const edgeStep = options.edgeStep ?? 0.1;
  const maxIters = options.maxIters ?? 5000;
  const rng = mulberry32(options.seed ?? 1);
  const events: PlannerEvent[] | null = options.recordEvents === false ? null : [];
  const stats: PlannerStats = { iterations: 0, collisionChecks: 0, nodes: 0, pathLength: 0 };

  if (!checkValid(space, qStart, stats) || !checkValid(space, qGoal, stats)) {
    return { path: null, stats, events: events ?? [] };
  }

  let treeA = SearchTree.rootedAt(qStart);
  let treeB = SearchTree.rootedAt(qGoal);
  let swapped = false;

  for (let it = 1; it <= maxIters; it++) {
    stats.iterations = it;
    stats.nodes = treeA.nodes.length + treeB.nodes.length;
    const qRand = space.sampleUniform(rng);
    emit(events, { kind: "sample", q: qRand, iteration: it }, stats, options.onEvent);

    const nearA = treeA.nearest(qRand);
    const qNear = treeA.nodes[nearA];
    const qNew = steer(space, qNear, qRand, step);
    const segLen = space.distance(qNear, qNew);

    if (segLen > 1e-9 && edgeFree(space, qNear, qNew, edgeStep, stats)) {
      const idxA = treeA.add(qNew, nearA, segLen);
      stats.nodes = treeA.nodes.length + treeB.nodes.length;
      emit(
        events,
        { kind: "extend", qFrom: qNear, qTo: qNew, tree: swapped ? "goal" : "start" },
        stats,
        options.onEvent,
      );

      let idxB = treeB.nearest(qNew);
      while (true) {
        const cur = treeB.nodes[idxB];
        const dist = space.distance(cur, qNew);
        if (dist <= 1e-9) {
          stats.nodes = treeA.nodes.length + treeB.nodes.length;
          emit(events, { kind: "connect", qFrom: cur, qTo: qNew }, stats, options.onEvent);
          const pathA = treeA.pathTo(idxA);
          const pathB = treeB.pathTo(idxB);
          const full = swapped ? pathB.concat(pathA.reverse().slice(1)) : pathA.concat(pathB.reverse().slice(1));
          stats.pathLength = computePathLength(full);
          return { path: full, stats, events: events ?? [] };
        }
        const qStep: Vec2 = dist <= step ? [qNew[0], qNew[1]] : steer(space, cur, qNew, step);
        if (!edgeFree(space, cur, qStep, edgeStep, stats)) break;
        idxB = treeB.add(qStep, idxB, space.distance(cur, qStep));
        stats.nodes = treeA.nodes.length + treeB.nodes.length;
        emit(
          events,
          { kind: "extend", qFrom: cur, qTo: qStep, tree: swapped ? "start" : "goal" },
          stats,
          options.onEvent,
        );
      }
    }

    const tmp = treeA;
    treeA = treeB;
    treeB = tmp;
    swapped = !swapped;
  }

  stats.nodes = treeA.nodes.length + treeB.nodes.length;
  return { path: null, stats, events: events ?? [] };
}

export function rrtStar(
  space: PlanarStateSpace,
  qStart: Vec2,
  qGoal: Vec2,
  options: PlannerOptions = {},
): PlanResult {
  const step = options.stepSize ?? defaultStepSize(space);
  const edgeStep = options.edgeStep ?? 0.1;
  const goalBias = options.goalBias ?? 0.25;
  const radius = options.rewireRadius ?? 1.3 * step;
  const refineIters = options.refineIters ?? 50;
  const maxIters = options.maxIters ?? 8000;
  const rng = mulberry32(options.seed ?? 1);
  const events: PlannerEvent[] | null = options.recordEvents === false ? null : [];
  const stats: PlannerStats = { iterations: 0, collisionChecks: 0, nodes: 0, pathLength: 0 };

  if (!checkValid(space, qStart, stats) || !checkValid(space, qGoal, stats)) {
    return { path: null, stats, events: events ?? [] };
  }

  const tree = SearchTree.rootedAt(qStart);
  let goalIdx: number | null = null;
  let firstFoundIter: number | null = null;

  for (let it = 1; it <= maxIters; it++) {
    if (firstFoundIter !== null && it - firstFoundIter > refineIters) break;
    stats.iterations = it;
    stats.nodes = tree.nodes.length;

    const bias = goalIdx !== null ? 0.05 : goalBias;
    const qRand: Vec2 = rng() < bias ? [qGoal[0], qGoal[1]] : space.sampleUniform(rng);
    emit(events, { kind: "sample", q: qRand, iteration: it }, stats, options.onEvent);

    const nearIdx = tree.nearest(qRand);
    const qNew = steer(space, tree.nodes[nearIdx], qRand, step);
    const dNear = space.distance(tree.nodes[nearIdx], qNew);
    if (dNear <= 1e-9 || !edgeFree(space, tree.nodes[nearIdx], qNew, edgeStep, stats)) continue;

    const candidates = tree.near(qNew, radius, 5);
    if (!candidates.includes(nearIdx)) candidates.push(nearIdx);

    let bestParent = nearIdx;
    let bestEdgeCost = dNear;
    const sortedCands = candidates
      .filter((n) => n !== goalIdx)
      .sort(
        (a, b) =>
          tree.costs[a] +
          space.distance(tree.nodes[a], qNew) -
          (tree.costs[b] + space.distance(tree.nodes[b], qNew)),
      );
    for (const c of sortedCands) {
      const d = space.distance(tree.nodes[c], qNew);
      if (tree.costs[c] + d >= tree.costs[bestParent] + bestEdgeCost - 1e-9) break;
      if (edgeFree(space, tree.nodes[c], qNew, edgeStep, stats)) {
        bestParent = c;
        bestEdgeCost = d;
        break;
      }
    }

    if (goalIdx !== null && space.distance(qNew, qGoal) <= 1e-9) {
      if (tree.costs[bestParent] + bestEdgeCost < tree.costs[goalIdx] - 1e-9) {
        const oldParent = tree.parents[goalIdx];
        tree.rewire(goalIdx, bestParent, bestEdgeCost);
        emit(
          events,
          {
            kind: "rewire",
            qChild: qGoal,
            qOldParent: tree.nodes[oldParent],
            qNewParent: tree.nodes[bestParent],
          },
          stats,
          options.onEvent,
        );
      }
      continue;
    }

    const newIdx = tree.add(qNew, bestParent, bestEdgeCost);
    stats.nodes = tree.nodes.length;
    emit(events, { kind: "extend", qFrom: tree.nodes[bestParent], qTo: qNew, tree: "start" }, stats, options.onEvent);

    for (const nb of candidates) {
      if (nb === bestParent || nb === goalIdx) continue;
      const d = space.distance(qNew, tree.nodes[nb]);
      if (tree.costs[newIdx] + d < tree.costs[nb] - 1e-9 && edgeFree(space, qNew, tree.nodes[nb], edgeStep, stats)) {
        const oldParent = tree.parents[nb];
        tree.rewire(nb, newIdx, d);
        emit(
          events,
          {
            kind: "rewire",
            qChild: tree.nodes[nb],
            qOldParent: tree.nodes[oldParent],
            qNewParent: qNew,
          },
          stats,
          options.onEvent,
        );
      }
    }

    const dGoal = space.distance(qNew, qGoal);
    if (dGoal <= 1e-9 && goalIdx === null) {
      goalIdx = newIdx;
      firstFoundIter = it;
      emit(events, { kind: "connect", qFrom: tree.nodes[bestParent], qTo: qGoal }, stats, options.onEvent);
    } else if (
      dGoal <= step &&
      (goalIdx === null || tree.costs[newIdx] + dGoal < tree.costs[goalIdx] - 1e-9)
    ) {
      if (edgeFree(space, qNew, qGoal, edgeStep, stats)) {
        if (goalIdx === null) {
          goalIdx = tree.add(qGoal, newIdx, dGoal);
          stats.nodes = tree.nodes.length;
          firstFoundIter = it;
          emit(events, { kind: "connect", qFrom: qNew, qTo: qGoal }, stats, options.onEvent);
        } else {
          const oldParent = tree.parents[goalIdx];
          tree.rewire(goalIdx, newIdx, dGoal);
          emit(
            events,
            {
              kind: "rewire",
              qChild: qGoal,
              qOldParent: tree.nodes[oldParent],
              qNewParent: qNew,
            },
            stats,
            options.onEvent,
          );
        }
      }
    }
  }

  stats.nodes = tree.nodes.length;
  const path = goalIdx !== null ? tree.pathTo(goalIdx) : null;
  stats.pathLength = computePathLength(path);
  return { path, stats, events: events ?? [] };
}

function astar(nodes: Vec2[], adj: Map<number, number>[], goal: Vec2): number[] | null {
  const gCost = new Map<number, number>([[0, 0]]);
  const cameFrom = new Map<number, number>();
  const heap: { f: number; node: number }[] = [{ f: Math.hypot(nodes[0][0] - goal[0], nodes[0][1] - goal[1]), node: 0 }];

  while (heap.length > 0) {
    let minIdx = 0;
    for (let i = 1; i < heap.length; i++) {
      if (heap[i].f < heap[minIdx].f) minIdx = i;
    }
    const { node: cur } = heap[minIdx];
    heap[minIdx] = heap[heap.length - 1];
    heap.pop();

    if (cur === 1) {
      const path = [1];
      while (path[path.length - 1] !== 0) {
        path.push(cameFrom.get(path[path.length - 1])!);
      }
      path.reverse();
      return path;
    }

    for (const [nb, w] of adj[cur].entries()) {
      const cand = gCost.get(cur)! + w;
      if (cand < (gCost.get(nb) ?? Infinity)) {
        gCost.set(nb, cand);
        cameFrom.set(nb, cur);
        heap.push({ f: cand + Math.hypot(nodes[nb][0] - goal[0], nodes[nb][1] - goal[1]), node: nb });
      }
    }
  }
  return null;
}

export function prm(
  space: PlanarStateSpace,
  qStart: Vec2,
  qGoal: Vec2,
  options: PlannerOptions = {},
): PlanResult {
  const nSamples = options.nSamples ?? 150;
  const kNeighbors = options.kNeighbors ?? 12;
  const connectDist = options.maxConnectDist ?? 0.5 * spaceExtent(space);
  const edgeStep = options.edgeStep ?? 0.1;
  const maxIters = options.maxIters ?? 1500;
  const rng = mulberry32(options.seed ?? 1);
  const events: PlannerEvent[] | null = options.recordEvents === false ? null : [];
  const stats: PlannerStats = { iterations: 0, collisionChecks: 0, nodes: 0, pathLength: 0 };

  if (!checkValid(space, qStart, stats) || !checkValid(space, qGoal, stats)) {
    return { path: null, stats, events: events ?? [] };
  }

  const nodes: Vec2[] = [[qStart[0], qStart[1]], [qGoal[0], qGoal[1]]];
  const adj: Map<number, number>[] = [new Map(), new Map()];
  const validEdges = new Set<string>();
  const blockedEdges = new Set<string>();

  const growRoadmap = (targetNew: number): boolean => {
    let added = 0;
    while (added < targetNew && stats.iterations < maxIters) {
      stats.iterations += 1;
      stats.nodes = nodes.length;
      const q = space.sampleUniform(rng);
      emit(events, { kind: "sample", q, iteration: stats.iterations }, stats, options.onEvent);
      if (checkValid(space, q, stats) && !nodes.some((n) => allClose(q, n, 1e-6, 1e-5))) {
        nodes.push(q);
        adj.push(new Map());
        added += 1;
        stats.nodes = nodes.length;
        emit(events, { kind: "extend", qFrom: q, qTo: q, tree: "roadmap" }, stats, options.onEvent);
      }
    }

    for (let i = 0; i < nodes.length; i++) {
      const dists: { j: number; d: number }[] = [];
      for (let j = 0; j < nodes.length; j++) {
        if (i !== j) dists.push({ j, d: space.distance(nodes[i], nodes[j]) });
      }
      dists.sort((a, b) => a.d - b.d);
      let links = 0;
      for (const { j, d } of dists) {
        if (d > connectDist) break;
        const ek = `${Math.min(i, j)}:${Math.max(i, j)}`;
        if (!blockedEdges.has(ek)) {
          adj[i].set(j, d);
          adj[j].set(i, d);
          links += 1;
          if (links >= kNeighbors) break;
        }
      }
    }
    return added > 0;
  };

  growRoadmap(nSamples);
  while (true) {
    const cand = astar(nodes, adj, qGoal);
    if (cand === null) {
      if (!growRoadmap(100)) break;
      continue;
    }
    let blocked = false;
    for (let i = 0; i < cand.length - 1; i++) {
      const u = cand[i];
      const v = cand[i + 1];
      const ek = `${Math.min(u, v)}:${Math.max(u, v)}`;
      if (validEdges.has(ek)) continue;
      if (edgeFree(space, nodes[u], nodes[v], edgeStep, stats)) {
        validEdges.add(ek);
      } else {
        blockedEdges.add(ek);
        adj[u].delete(v);
        adj[v].delete(u);
        blocked = true;
        break;
      }
    }
    if (!blocked) {
      stats.nodes = nodes.length;
      emit(events, { kind: "connect", qFrom: nodes[cand[cand.length - 2]], qTo: qGoal }, stats, options.onEvent);
      const path = cand.map((idx): Vec2 => [nodes[idx][0], nodes[idx][1]]);
      stats.pathLength = computePathLength(path);
      return { path, stats, events: events ?? [] };
    }
  }

  stats.nodes = nodes.length;
  return { path: null, stats, events: events ?? [] };
}

export function plan(
  name: PlannerName,
  space: PlanarStateSpace,
  qStart: Vec2,
  qGoal: Vec2,
  options: PlannerOptions = {},
): PlanResult {
  switch (name) {
    case "RRT":
      return rrt(space, qStart, qGoal, options);
    case "RRT-Connect":
      return rrtConnect(space, qStart, qGoal, options);
    case "RRT*":
      return rrtStar(space, qStart, qGoal, options);
    case "PRM":
      return prm(space, qStart, qGoal, options);
  }
}
