// @vitest-environment jsdom
import { readFileSync } from "node:fs";
import { resolve } from "node:path";
import { describe, expect, it, vi } from "vitest";
import { UR5_JOINT_NAMES, parseUr5, poseGap, toolPose } from "../core/ur5";
import type { Ur5IkFixture } from "../core/ur5";

// The 3D model is robots/ur5/ur5.urdf itself, loaded by urdf-loader. The IK branches are golden data
// from Python's exact URKinematics: web/fixtures/ur5_ik.json, exported by `python tools/export_fixtures.py`.
const here = __dirname; // jsdom (for DOMParser) gives import.meta.url an http: scheme
const urdf = readFileSync(resolve(here, "../../../robots/ur5/ur5.urdf"), "utf8");
const fixture: Ur5IkFixture = JSON.parse(readFileSync(resolve(here, "../../fixtures/ur5_ik.json"), "utf8"));

describe("UR5 in three.js matches Python's FK and IK", () => {
  const robot = parseUr5(urdf);

  it("has the six revolute joints in the fixture's order", () => {
    expect(UR5_JOINT_NAMES).toEqual(fixture.joint_names);
    for (const name of UR5_JOINT_NAMES) expect(robot.joints[name].jointType).toBe("revolute");
  });

  for (const target of fixture.targets) {
    it(`${target.name}: FK of the seed configuration is the target pose`, () => {
      const gap = poseGap(toolPose(robot, target.q_seed), target.pose);
      expect(gap.position).toBeLessThan(1e-9);
      expect(gap.angle).toBeLessThan(1e-9);
    });

    it(`${target.name}: every one of the ${target.solutions.length} IK branches lands on the same pose`, () => {
      expect(target.solutions.length).toBeGreaterThan(0);
      for (const q of target.solutions) {
        const gap = poseGap(toolPose(robot, q), target.pose);
        expect(gap.position).toBeLessThan(1e-9);
        expect(gap.angle).toBeLessThan(1e-9);
      }
    });
  }

  it("poseGap measures distance in metres and rotation in radians", () => {
    const a = toolPose(robot, [0, 0, 0, 0, 0, 0]);
    const b = toolPose(robot, [0, 0, 0, 0, 0, 0.5]); // wrist 3 spins the flange about its own axis
    expect(poseGap(a, b).position).toBeLessThan(1e-12);
    expect(poseGap(a, b).angle).toBeCloseTo(0.5, 12);
  });
});

describe("<ur5-viewer>", () => {
  it("keeps its static figure when the browser has no WebGL (jsdom has none)", async () => {
    vi.spyOn(console, "error").mockImplementation(() => {}); // jsdom: "getContext() not implemented"
    const { registerUr5Viewer } = await import("../widgets/ur5-viewer");
    registerUr5Viewer();
    const el = document.createElement("ur5-viewer");
    el.dataset.preset = "chapter03";
    el.innerHTML = '<img alt="IK branches figure">';
    document.body.append(el);
    await vi.waitFor(() => expect(el.shadowRoot?.querySelector("slot")).not.toBeNull());
    expect(el.shadowRoot!.textContent).toContain("no WebGL");
    el.remove();
    vi.restoreAllMocks();
  });
});
