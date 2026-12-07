import { Matrix4 } from "three";
import URDFLoader from "urdf-loader";
import type { URDFRobot } from "urdf-loader";

/**
 * The UR5 for the browser: robots/ur5/ur5.urdf parsed by urdf-loader (the same file Python's
 * URDFKinematics reads), plus the two numbers the 3D widget reports. No IK lives here: the IK branches
 * come from Python's exact URKinematics through web/fixtures/ur5_ik.json.
 */

export const UR5_JOINT_NAMES = [
  "shoulder_pan_joint",
  "shoulder_lift_joint",
  "elbow_joint",
  "wrist_1_joint",
  "wrist_2_joint",
  "wrist_3_joint",
] as const;

export const TOOL_LINK = "ee_link";

/** A 4x4 homogeneous transform, row-major, like numpy's. */
export type Pose = number[][];

/** web/fixtures/ur5_ik.json (from tools/export_fixtures.py). */
export interface Ur5IkFixture {
  schema_version: number;
  joint_names: string[];
  targets: { name: string; q_seed: number[]; pose: Pose; solutions: number[][] }[];
}

/**
 * Parse URDF text into a three.js robot, synchronously and without fetching anything: the joints and
 * links, plus (optionally) the URDF's collision primitives as visible shapes. The real visual meshes are
 * loaded separately, in the browser only (widgets/ur5-scene.ts).
 */
export function parseUr5(urdf: string, geometry: "none" | "collision" = "none"): URDFRobot {
  const loader = new URDFLoader();
  loader.parseVisual = false;
  loader.parseCollision = geometry === "collision";
  return loader.parse(urdf);
}

export function setJoints(robot: URDFRobot, q: readonly number[]): void {
  UR5_JOINT_NAMES.forEach((name, i) => robot.setJointValue(name, q[i]));
}

/** Forward kinematics through the three.js scene graph: base_link -> ee_link, row-major. */
export function toolPose(robot: URDFRobot, q: readonly number[]): Pose {
  setJoints(robot, q);
  robot.updateMatrixWorld(true);
  const base = new Matrix4().copy(robot.matrixWorld).invert();
  const e = base.multiply(robot.links[TOOL_LINK].matrixWorld).elements; // column-major
  return [0, 1, 2, 3].map((r) => [0, 1, 2, 3].map((c) => e[c * 4 + r]));
}

/** How far apart two poses are: position in metres, rotation angle in radians. */
export function poseGap(a: Pose, b: Pose): { position: number; angle: number } {
  const position = Math.hypot(a[0][3] - b[0][3], a[1][3] - b[1][3], a[2][3] - b[2][3]);
  // R = Ra^T Rb. Its trace gives 2 cos(angle) + 1 and its skew part 2 sin(angle) * axis; atan2 of the
  // two stays accurate for tiny angles, where acos of the trace alone would not.
  const R = [0, 1, 2].map((i) => [0, 1, 2].map((j) => a[0][i] * b[0][j] + a[1][i] * b[1][j] + a[2][i] * b[2][j]));
  const sin2 = Math.hypot(R[2][1] - R[1][2], R[0][2] - R[2][0], R[1][0] - R[0][1]);
  const angle = Math.atan2(sin2, R[0][0] + R[1][1] + R[2][2] - 1);
  return { position, angle };
}

/** The live readout: where the tool is, or how far it is from the target. */
export function describe(pose: Pose, target: Pose | null): string {
  if (!target) {
    const [x, y, z] = [0, 1, 2].map((r) => pose[r][3].toFixed(3));
    return `Tool at x ${x}, y ${y}, z ${z} m`;
  }
  const gap = poseGap(pose, target);
  return `Tool to target: ${(gap.position * 1000).toFixed(1)} mm, ${((gap.angle * 180) / Math.PI).toFixed(1)}°`;
}
