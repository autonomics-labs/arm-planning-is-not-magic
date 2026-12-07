# Upgrading to 2.0 (coming in 2.0)

> **Nothing has been removed yet.** Version 2.0.0 isn't out. In 1.x, every name below still works, and using it prints
> a `FutureWarning` that links to this page. The chapters, notebooks, demos and exercises don't use any of them, so
> if you only follow the course, nothing changes for you.

2.0.0 will remove only names that were deprecated in 1.1.0. If your own scripts use them, switch to the replacement
now, or pin 1.x: `pip install "arm-planning-is-not-magic>=1.1,<2.0"` (or `git checkout v1.1.1`). The full guide, with
search-and-replace recipes, arrives with 2.0.

**Find them in your code:**

```bash
grep -rnE "from (core|visualization) import [A-Z]|from visualization import (plot_|animate_)" .
grep -rnE "quaternion_to_rotation_matrix|rotation_matrix_to_quaternion|euler_to_rotation_matrix|transform_to_pose|solve_from_position|get_end_effector_pose|visualize_trajectory_path|add_text|plot_multi_planner_|plot_ee_components_over_time" .
```

## 1. Package-level names from `core` and `visualization`

Import each name from its own module.

| Instead of | Use |
|---|---|
| `from core import` `RobotModel`, `UR5RobotModel` | `from core.robot_model import …` |
| `from core import` `JointStateSpace` | `from core.state_space import …` |
| `from core import` `CollisionManager`, `CollisionShape`, `Box`, `Sphere`, `Cylinder`, `NullCollisionManager`, `ShapeCollisionManager` | `from core.collision_manager import …` |
| `from visualization import` `plot_joint_trajectory`, `plot_joint_comparison`, `plot_velocity_profile`, `plot_acceleration_profile`, `plot_phase_portrait` | `from visualization.trajectory_plots import …` |
| `from visualization import` `plot_ee_path_3d`, `plot_ee_path_with_waypoints` | `from visualization.path_3d import …` |
| `from visualization import` `RobotVisualizer`, `animate_trajectory` | `from visualization.robot_visualizer import …` |
| `from visualization import` `HeadlessVisualizer`, `Scene`, `SceneObstacle` | `from visualization.scene import …` |
| `from visualization import` `MeshcatVisualizer`, `MESHCAT_AVAILABLE` | `from visualization.meshcat_visualizer import …` |

## 2. Rotation helpers in `core.pose_utils`

Use SciPy's `Rotation` (`from scipy.spatial.transform import Rotation`).

| Instead of | Use |
|---|---|
| `quaternion_to_rotation_matrix(q)` | `Rotation.from_quat(q).as_matrix()` (both use `[x, y, z, w]`) |
| `rotation_matrix_to_quaternion(R)` | `Rotation.from_matrix(R).as_quat()` |
| `euler_to_rotation_matrix(roll, pitch, yaw)` | `Rotation.from_euler("xyz", [roll, pitch, yaw]).as_matrix()` |
| `make_transform(position, quaternion)` | `make_transform(position, Rotation.from_quat(q).as_matrix())` |
| `make_transform(position, [roll, pitch, yaw])` | `make_transform(position, Rotation.from_euler("xyz", rpy).as_matrix())` |
| `transform_to_pose(T)` | `T[:3, 3]` and `Rotation.from_matrix(T[:3, :3]).as_quat()` |
| `solver.solve_from_position(position, R)` | `solver.solve(make_transform(position, R))` (keep any `reference_q=` keyword) |

## 3. Visualizer methods (`MeshcatVisualizer` and `HeadlessVisualizer`)

| Instead of | Use |
|---|---|
| `viz.get_end_effector_pose()` | the robot model's forward kinematics: `T = robot.fk(q)` |
| `viz.visualize_trajectory_path(trajectory)` | `viz.visualize_path(trajectory, show_waypoints=False)` (it sampled every 5th point by default: slice `trajectory[::5]` to match) |
| `viz.add_text(label, position)` | `viz.add_marker(position)` for the dot, and `print(label)` for the label |

## 4. Plot helpers in `visualization.path_3d`

| Instead of | Use |
|---|---|
| `plot_multi_planner_3d(results, fk)` | `extract_ee_positions(path, fk)` per planner on one 3D axis, or one `plot_ee_path_3d` figure each |
| `plot_multi_planner_grid(results, fk)` | one `plot_ee_path_3d` figure per planner, or `extract_ee_positions` with Matplotlib subplots |
| `plot_ee_components_over_time(t, trajectory, fk)` | `plot_ee_components(t, trajectory, fk)` (same arguments) |
