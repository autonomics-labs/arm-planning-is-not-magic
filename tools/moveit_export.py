#!/usr/bin/env python3
"""Export a course scene and the course's limits and planner settings as MoveIt 2 config files. No ROS needed.

Chapter 12 (docs/12_production_robot.md) uses these files to plan demo 00's problem in MoveIt 2 and compare.

    python tools/moveit_export.py                       # demo 00 -> moveit_export/
    python tools/moveit_export.py --out DIR --group ur_manipulator

It writes three files:

    demo00.scene         the obstacles, in MoveIt's plain-text planning-scene format (RViz: Scene Objects > Import,
                         or PlanningScene.load_geometry_from_file)
    joint_limits.yaml    the URDF's position limits plus the demo's velocity/acceleration limits and a jerk limit,
                         read by MoveIt's time parameterization (TOTG) and Ruckig smoothing
    ompl_planning.yaml   a complete OMPL pipeline: planners with the course's step and goal bias, the edge
                         resolution converted to MoveIt's units, and the request/response adapters

Two conversions are not one to one, and the files say so in comments:

* Edge resolution. MoveIt sets OMPL's ``longest_valid_segment_fraction`` as a fraction of the planning group's
  maximum extent, which MoveIt defines as the SUM of the joint ranges (JointModelGroup::getMaximumExtent), and it
  measures distance as the sum of |dq|. For UR's own description (five joints of +-2pi, the elbow +-pi) the extent
  is 69.1 rad, so the course's 0.05 rad becomes 0.05 / 69.1. The course's OMPLPlanner divides by OMPL's own
  extent instead (the Euclidean diagonal, 28.8 rad): the same knob in different units.
* Step size (OMPL ``range``). The course measures it with the Euclidean joint distance and MoveIt with the sum of
  |dq|, so the same number is a somewhat shorter step in MoveIt. The exported step and goal bias are the from-scratch
  planners' (planners/scratch.py); the course's OMPLPlanner keeps OMPL's own defaults.
"""

import argparse
import importlib.util
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from core.collision_manager import Box, Cylinder, Sphere  # noqa: E402
from core.kinematics.urdf_kinematics import URDFKinematics  # noqa: E402
from core.robot_model import UR5RobotModel  # noqa: E402
from core.state_space import JointStateSpace  # noqa: E402
from planners.scratch import _default_step_size  # noqa: E402

UR_DESCRIPTION_RANGES = (4 * np.pi,) * 2 + (2 * np.pi,) + (4 * np.pi,) * 3   # ur_description's UR5 joint ranges
OMPL_EDGE_STEP = 0.05     # planners/ompl.py: OMPLPlanner's default edge_step [rad]
JERK_LIMIT = 5.0          # demos/09_toppra_vs_ruckig.py's default Ruckig jerk limit [rad/s^3]


def _number(x):
    return f"{float(x):.6g}"


def scene_text(name, obstacles):
    """MoveIt's .scene format (PlanningScene::saveGeometryToStream): one object per obstacle, in the planning frame."""
    lines = [name]
    for i, obstacle in enumerate(obstacles):
        shape = obstacle.shape
        object_id = obstacle.label.replace(" ", "_") or f"obstacle_{i}"
        lines += [f"* {object_id}", "0 0 0", "0 0 0 1", "1"]          # object pose (identity), then 1 shape
        if isinstance(shape, Box):
            lines += ["box", " ".join(map(_number, shape.size))]     # full side lengths, as in the course
        elif isinstance(shape, Sphere):
            lines += ["sphere", _number(shape.radius)]
        elif isinstance(shape, Cylinder):                            # both have their axis along z
            lines += ["cylinder", f"{_number(shape.radius)} {_number(shape.height)}"]
        else:
            raise TypeError(f"no MoveIt equivalent for {type(shape).__name__}")
        lines += [" ".join(map(_number, shape.center)), "0 0 0 1"]    # shape pose: centre, no rotation
        lines += [" ".join(map(_number, obstacle.color)), "0"]       # RGBA, then 0 subframes
    return "\n".join(lines + ["."]) + "\n"


def joint_limits_yaml(kinematics, v_max, a_max, j_max):
    """MoveIt's joint_limits.yaml. Every number is written as a float: ROS 2 parameters are typed, and MoveIt
    rejects an integer max_velocity ("expected [double] got [integer]")."""
    lower, upper = kinematics.joint_limits()
    rows = ["# From tools/moveit_export.py: the course's URDF limits and demo 00's velocity/acceleration limits.",
            "joint_limits:"]
    for k, joint in enumerate(kinematics.joints):
        rows += [f"  {joint.name}:",
                 "    has_position_limits: true", f"    min_position: {float(lower[k])!r}",
                 f"    max_position: {float(upper[k])!r}",
                 "    has_velocity_limits: true", f"    max_velocity: {float(v_max[k])!r}",
                 "    has_acceleration_limits: true", f"    max_acceleration: {float(a_max[k])!r}",
                 "    has_jerk_limits: true", f"    max_jerk: {float(j_max)!r}"]
    return "\n".join(rows) + "\n"


def ompl_yaml(group, step_size, edge_step, moveit_extent):
    fraction = edge_step / moveit_extent
    return f"""# From tools/moveit_export.py. Group name: read it from your SRDF (Jazzy's ur_moveit_config: ur_manipulator).
planning_plugins: [ompl_interface/OMPLPlanner]
request_adapters:
  - default_planning_request_adapters/ResolveConstraintFrames
  - default_planning_request_adapters/ValidateWorkspaceBounds
  - default_planning_request_adapters/CheckStartStateBounds
  - default_planning_request_adapters/CheckStartStateCollision
response_adapters:                                   # after planning, in order:
  - default_planning_response_adapters/AddTimeOptimalParameterization   # TOTG: chapter 08's job (not TOPP-RA)
  - default_planning_response_adapters/AddRuckigTrajectorySmoothing     # chapter 09's jerk limits
  - default_planning_response_adapters/ValidateSolution                 # re-checks the waypoints only
{group}:
  default_planner_config: RRTConnectkConfigDefault
  planner_configs: [RRTConnectkConfigDefault, RRTkConfigDefault, RRTstarkConfigDefault, PRMkConfigDefault]
  # Course edge_step {edge_step:g} rad. MoveIt's extent is the SUM of the joint ranges ({moveit_extent:.1f} rad here),
  # not OMPL's Euclidean diagonal, so the fraction is {edge_step:g} / {moveit_extent:.1f}.
  longest_valid_segment_fraction: {fraction:.6f}
planner_configs:          # range and goal_bias: the from-scratch planners' (planners/scratch.py; Euclidean metric)
  RRTConnectkConfigDefault: {{type: geometric::RRTConnect, range: {step_size:g}}}
  RRTkConfigDefault: {{type: geometric::RRT, range: {step_size:g}, goal_bias: 0.2}}
  RRTstarkConfigDefault: {{type: geometric::RRTstar, range: {step_size:g}, goal_bias: 0.25}}
  PRMkConfigDefault: {{type: geometric::PRM}}           # the course's PRM is lazy: it checks edges only on demand
"""


def load_demo(name):
    spec = importlib.util.spec_from_file_location(name, ROOT / "demos" / f"{name}.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def export(out, group="<group>", moveit_extent=float(sum(UR_DESCRIPTION_RANGES))):
    """Write the three files for demo 00 into ``out`` and return their paths."""
    demo = load_demo("00_start_here")
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    step_size = _default_step_size(JointStateSpace(UR5RobotModel(collision_manager=None)))
    files = {
        "demo00.scene": scene_text("course_demo_00", demo.SCENE.obstacles),
        "joint_limits.yaml": joint_limits_yaml(URDFKinematics(), demo.UR5_VEL_LIMITS, demo.UR5_ACC_LIMITS, JERK_LIMIT),
        "ompl_planning.yaml": ompl_yaml(group, step_size, OMPL_EDGE_STEP, moveit_extent),
    }
    for filename, text in files.items():
        (out / filename).write_text(text)
    return [out / filename for filename in files]


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--out", default="moveit_export", help="output directory (default: moveit_export)")
    parser.add_argument("--group", default="ur_manipulator",
                        help="the MoveIt planning group, from your SRDF (default: Jazzy ur_moveit_config's)")
    parser.add_argument("--moveit-extent", type=float, default=float(sum(UR_DESCRIPTION_RANGES)),
                        help="sum of the MoveIt robot's joint ranges [rad] (default: UR's ur_description, 69.1)")
    args = parser.parse_args(argv)
    for path in export(args.out, args.group, args.moveit_extent):
        print(f"wrote {path}")


if __name__ == "__main__":
    main()
