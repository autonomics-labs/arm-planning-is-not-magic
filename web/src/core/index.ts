export * from "./prng";
export * from "./planar2link";
export * from "./planners";
export * from "./edgeCheck";
export * from "./smoothing";
export * from "./jacobian";

import { DEFAULT_CHAPTER01_OBSTACLES, CircleObstacle, Vec2 } from "./planar2link";

export const CHAPTER01_PRESET = {
  l1: 1.0,
  l2: 0.8,
  q: [-0.55, 0.95] as Vec2,
  obstacles: DEFAULT_CHAPTER01_OBSTACLES.map((o) => ({ ...o })),
};

export const CHAPTER04_EDGE_PRESET = {
  l1: 1.0,
  l2: 0.8,
  qStart: [0.25, -0.7] as Vec2,
  qGoal: [0.25, 1.2] as Vec2,
  edgeStep: 0.5,
  obstacles: [{ cx: 1.308, cy: 0.334, r: 0.075, label: "Thin wall" }] as CircleObstacle[],
};
