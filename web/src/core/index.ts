export * from "./prng";
export * from "./planar2link";
export * from "./planners";
export * from "./edgeCheck";
export * from "./smoothing";

import { DEFAULT_CHAPTER01_OBSTACLES, CircleObstacle, Vec2 } from "./planar2link";

export interface CSpaceTwinPreset {
  l1: number;
  l2: number;
  q: Vec2;
  obstacles: CircleObstacle[];
}

export interface EdgeTunnelPreset {
  l1: number;
  l2: number;
  qStart: Vec2;
  qGoal: Vec2;
  edgeStep: number;
  obstacles: CircleObstacle[];
}

export const CHAPTER01_PRESET: CSpaceTwinPreset = {
  l1: 1.0,
  l2: 0.8,
  q: [-0.55, 0.95],
  obstacles: DEFAULT_CHAPTER01_OBSTACLES.map((o) => ({ ...o })),
};

export const CHAPTER04_EDGE_PRESET: EdgeTunnelPreset = {
  l1: 1.0,
  l2: 0.8,
  qStart: [0.25, -0.7],
  qGoal: [0.25, 1.2],
  edgeStep: 0.5,
  obstacles: [{ cx: 1.308, cy: 0.334, r: 0.075, label: "Thin wall" }],
};
