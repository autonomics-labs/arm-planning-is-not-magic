"""Plan demo 00's problem in MoveIt 2, headless, from the files tools/moveit_export.py writes. OPTIONAL: needs ROS 2.

Appendix A4's walkthrough. Nothing in the course or its CI needs ROS; this script runs inside the Docker image that
tools/moveit_check/Dockerfile builds (ROS 2 Jazzy, MoveIt 2, Universal Robots' UR5 description and MoveIt config):

    python tools/moveit_export.py --out moveit_export
    docker build -t course-moveit tools/moveit_check
    docker run --rm -v "$PWD":/work -w /work course-moveit python3 tools/moveit_check/moveit_check.py

It loads UR's UR5 (ur_description, ur_moveit_config) with the exported joint limits and OMPL pipeline, imports the
exported scene, then reports whether demo 00's start and goal are valid, and plans start -> goal a few times with
each planner. Every returned trajectory is re-checked with MoveIt's own collision checker every 0.01 rad, because
MoveIt's ValidateSolution step only checks the trajectory's waypoints (chapter 04's lesson).
"""

import argparse
import json
import math
import os
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import yaml
from moveit.core.robot_state import RobotState
from moveit.planning import MoveItPy, PlanRequestParameters
from moveit_configs_utils import MoveItConfigsBuilder

Q_START = [0.0, -math.pi / 2, math.pi / 2, -math.pi / 2, -math.pi / 2, 0.0]   # demos/00_start_here.py
Q_GOAL = [math.pi / 2, -math.pi / 2, math.pi / 2, -math.pi / 2, -math.pi / 2, 0.0]
JOINTS = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]


def ur5_description(out):
    """UR's own UR5 URDF and SRDF, expanded from their xacro files."""
    share = Path("/opt/ros/jazzy/share")
    urdf, srdf = out / "ur5.urdf", out / "ur5.srdf"
    urdf.write_text(subprocess.run(["xacro", str(share / "ur_description/urdf/ur.urdf.xacro"), "ur_type:=ur5",
                                    "name:=ur"], check=True, capture_output=True, text=True).stdout)
    srdf.write_text(subprocess.run(["xacro", str(share / "ur_moveit_config/srdf/ur.srdf.xacro"), "name:=ur"],
                                   check=True, capture_output=True, text=True).stdout)
    return urdf, srdf


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--export", default="moveit_export", help="the directory tools/moveit_export.py wrote")
    parser.add_argument("--scene", help="a .scene file to use instead of the exported demo00.scene, or none")
    parser.add_argument("--runs", type=int, default=3, help="plans per planner")
    parser.add_argument("--planners", default="RRTConnectkConfigDefault,RRTstarkConfigDefault")
    parser.add_argument("--configs", help="optional JSON list of joint vectors: print MoveIt's collision verdict for each")
    args = parser.parse_args()
    sys.stdout.reconfigure(line_buffering=True)   # MoveItPy can crash on exit; keep what was printed
    export = Path(args.export).resolve()   # MoveItConfigsBuilder resolves relative paths against the package
    pipeline = yaml.safe_load((export / "ompl_planning.yaml").read_text())
    group = next(k for k, v in pipeline.items() if isinstance(v, dict) and "planner_configs" in v
                 and isinstance(v["planner_configs"], list))

    urdf, srdf = ur5_description(export)
    config = (MoveItConfigsBuilder("ur", package_name="ur_moveit_config")
              .robot_description(file_path=str(urdf))
              .robot_description_semantic(file_path=str(srdf))
              .joint_limits(file_path=str(export / "joint_limits.yaml"))
              .to_moveit_configs()).to_dict()
    config.update({
        "planning_scene_monitor_options": {"name": "planning_scene_monitor", "robot_description": "robot_description",
                                           "joint_state_topic": "/joint_states", "wait_for_initial_state_timeout": 0.0,
                                           "attached_collision_object_topic": "/planning_scene_monitor",
                                           "publish_planning_scene_topic": "/publish_planning_scene",
                                           "monitored_planning_scene_topic": "/monitored_planning_scene"},
        "planning_pipelines": {"pipeline_names": ["ompl"]},
        "ompl": pipeline,
        "robot_description_planning": yaml.safe_load((export / "joint_limits.yaml").read_text()),
    })
    robot = MoveItPy(node_name="course_moveit_check", config_dict=config)
    model = robot.get_robot_model()
    arm = robot.get_planning_component(group)
    monitor = robot.get_planning_scene_monitor()
    with monitor.read_write() as scene:
        loaded = args.scene == "none" or scene.load_geometry_from_file(args.scene or str(export / "demo00.scene"))
        objects = sorted(o.id for o in scene.planning_scene_message.world.collision_objects)
    print(f"group {group}; scene loaded: {loaded}; objects: {objects}")

    def state(q):
        s = RobotState(model)
        s.set_joint_group_positions(group, np.asarray(q, dtype=float))
        s.update()
        return s

    def colliding(q):
        with monitor.read_only() as scene:
            return scene.is_state_colliding(robot_state=state(q), joint_model_group_name=group)

    print(f"start {'IN COLLISION' if colliding(Q_START) else 'valid'}; goal {'IN COLLISION' if colliding(Q_GOAL) else 'valid'}")
    if args.configs:
        verdicts = [bool(colliding(q)) for q in json.loads(Path(args.configs).read_text())]
        Path(args.configs).with_suffix(".moveit.json").write_text(json.dumps(verdicts))
        print(f"{sum(verdicts)} of {len(verdicts)} configurations in collision (written next to {args.configs})")

    for planner in args.planners.split(","):
        for run in range(args.runs):
            arm.set_start_state(robot_state=state(Q_START))
            arm.set_goal_state(robot_state=state(Q_GOAL))
            params = PlanRequestParameters(robot, "ompl")
            params.planning_pipeline, params.planner_id, params.planning_time = "ompl", planner, 5.0
            params.max_velocity_scaling_factor = params.max_acceleration_scaling_factor = 1.0
            t0 = time.perf_counter()
            result = arm.plan(single_plan_parameters=params)
            wall = time.perf_counter() - t0
            if not result:
                print(f"{planner} run {run + 1}: no plan ({wall:.2f} s)")
                continue
            msg = result.trajectory.get_robot_trajectory_msg().joint_trajectory
            order = [list(msg.joint_names).index(j) for j in JOINTS]
            points = [np.asarray(p.positions)[order] for p in msg.points]
            end = msg.points[-1].time_from_start
            dense = [a + (b - a) * k / max(1, math.ceil(np.abs(b - a).max() / 0.01))
                     for a, b in zip(points, points[1:]) for k in range(max(1, math.ceil(np.abs(b - a).max() / 0.01)))]
            hits = sum(colliding(q) for q in dense + [points[-1]])
            print(f"{planner} run {run + 1}: planned in {wall:.2f} s, {len(points)} waypoints, "
                  f"duration {end.sec + end.nanosec * 1e-9:.2f} s, {hits}/{len(dense) + 1} samples in collision at 0.01 rad")
    robot.shutdown()
    os._exit(0)   # MoveItPy 2.12's teardown can segfault (exit 139) after everything has run and printed


if __name__ == "__main__":
    main()
