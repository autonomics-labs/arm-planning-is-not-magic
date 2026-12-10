"""The capstone (optional): pick a cup off a shelf and put it on a side table, using every chapter.

    python -m exercises capstone                  # check your helpers, then score your entry against par
    python -m exercises capstone --solutions      # the same for the reference entry (what CI does)
    python -m exercises capstone --scene-seed 0   # practise on the public scene only
    python -m exercises capstone --json           # the result as JSON, to paste into a Discussion

You edit ``exercises/my_capstone.py``. This file is the scene and the referee: you don't need to edit it.

The referee trusts nothing an entry says about itself. It rejects an entry when
- it doesn't start at HOME, or its segments don't join up;
- the gripper isn't within 1 mm and 1 degree of the cup when it closes, or of the place pose when it opens;
- the cup is dropped in mid-air (a segment without the cup between two with it);
- any edge, sampled every 0.01 rad, is in collision or outside the joint limits, the cup included while it is held;
- the arm passes through the cup: standing on the shelf before the grasp, held, or standing on the table after the
  release, the cup must stay clear of the arm's links up to wrist 2 (only the gripper, wrist 3 and the tool, may reach
  into it);
- the TRACKED motion collides: each segment is timed with TOPP-RA (1 rad/s, 2 rad/s^2 per joint) and run through
  chapter 10's controller (PD + feedforward, 10 % model error, 1 kHz), and the arm's actual motion is checked.
A valid entry is scored on trajectory duration, collision checks (every call into the course's collision checker
while your entry plans, however you reach it), the worst tracking error, and how far the held cup leans. The
"no-spill" badge goes to an entry whose cup never leans more than 10 degrees on any scene.

Scored like the challenges (exercises/challenges.py): on 3 scene variants (seeds 1, 2, 3), each moving the cup along
the board and its place along the table; the score is the median, and an entry that fails any variant is invalid.
Seed 0 is the public scene the docs describe. NumPy's and Python's global random generators are seeded with the
scene seed before your entry runs; ``plan_free``'s shortcutting draws from ``scene.shortcuts``, seeded the same way. The referee's own checks are not counted.
"""

import importlib
from dataclasses import dataclass, field

import numpy as np

from core.collision_manager import Box, ShapeCollisionManager, segment_segment_distance
from core.kinematics.ur_kinematics import URKinematics
from core.path_smoothing import shortcut_smoothing, smooth_path
from core.robot_model import UR5RobotModel
from core.state_space import JointStateSpace
from exercises.challenges import (
    A_MAX,
    DEFAULT_SEEDS,
    PUBLIC_SEED,
    V_MAX,
    counting_collision_checks,
    median_results,
    seed_global_rngs,
)
from parameterization.toppra_parameterization import ToppraTimeParameterizer
from planners import ScratchPlanner

# --- The scene -------------------------------------------------------------------------------------------------
BOARD_TOP = 0.31                                      # top of the shelf's middle board [m]
SHELF = (
    Box([0.82, 0.00, 0.335], [0.04, 0.40, 0.67]),     # back panel
    Box([0.66, 0.20, 0.335], [0.36, 0.02, 0.67]),     # left side
    Box([0.66, -0.20, 0.335], [0.36, 0.02, 0.67]),    # right side
    Box([0.66, 0.00, 0.30], [0.36, 0.40, 0.02]),      # middle board
    Box([0.66, 0.00, 0.66], [0.36, 0.40, 0.02]),      # top board: the opening is 34 cm high and 38 cm wide
)
SIDE_TABLE = Box([0.00, 0.62, 0.10], [0.30, 0.20, 0.20])   # top at z = 0.20, to the robot's left
CUP_RADIUS, CUP_HEIGHT = 0.035, 0.12                  # an upright cylinder, grasped around its middle
GAP = 0.005                                           # it stands 5 mm above the board: no contact to model
HOME = np.array([0.0, -1.57, 1.57, -1.57, -1.57, 0.0])
# Tool orientations. In this URDF the gripper approaches along the tool's x axis (the first column of fk), and the
# tool's z axis is the cup's axis, pointing up, so the cup stands upright in the gripper.
R_PICK = np.eye(3)                                                       # approach along +x, into the shelf
R_PLACE = np.column_stack([[0, 1, 0], [-1, 0, 0], [0, 0, 1]]).astype(float)   # approach along +y, over the table
APPROACH = 0.12                                       # length of the straight approach and retreat [m]
LIFT = 0.02                                           # lift the cup off the board before pulling it out [m]

# --- The referee's settings ------------------------------------------------------------------------------------
EDGE_STEP = 0.01                                      # rad: every edge of an entry is re-checked this finely
NO_SPILL_DEG = 10.0                                   # the badge: the held cup never leans more than this
REACHED_MM, REACHED_DEG = 1.0, 1.0                    # how close "at the cup" has to be
TRACKED_SAMPLES = 400                                 # tracked states checked per segment


def cup_axis(T_tool):
    """The referee's model of the held cup: the ends of its axis (the tool's z axis, through the grasp point).

    With CUP_RADIUS around it, the axis makes a capsule as tall as the cylinder: it stops one radius short of each
    end, and the round caps make up the rest.
    """
    T = np.asarray(T_tool)
    half = CUP_HEIGHT / 2 - CUP_RADIUS
    return T[:3, 3] - half * T[:3, 2], T[:3, 3] + half * T[:3, 2]


def cup_clearance(robot, shapes, q):
    """How far the referee's cup is from the nearest shape at ``q`` [m]; negative means it is inside one. Exact: the
    same segment distances the collision checker uses for the arm's own capsules."""
    a, b = cup_axis(robot.fk(q))
    return min(float(type(s).segment_distances([s], a[None], b[None])[0, 0]) for s in shapes) - CUP_RADIUS


GRIPPER_LINK = 5                                      # links 5 and 6 (wrist 3, the tool) hold the cup


def cup_hits_arm(robot, q, axis):
    """Does the arm, apart from the gripper, overlap a cup whose axis is the points ``axis`` (``cup_axis``)?

    The cup standing on the shelf or the table is an obstacle like any other, and the held cup is part of the robot:
    either way, the arm's capsules on links 0 to 4 must stay clear of it. Only the gripper side (links 5 and 6, which
    surround the cup when it grasps it) may reach into it (#96).
    """
    starts, ends = robot.capsule_segments(q)
    links = list(robot.CAPSULE_LINKS) + list(robot.housings[0])
    radii = np.concatenate((robot.link_radii, robot.housings[1]))
    a, b = np.asarray(axis)[0].tolist(), np.asarray(axis)[-1].tolist()
    return any(segment_segment_distance(starts[k].tolist(), ends[k].tolist(), a, b) <= radii[k] + CUP_RADIUS
               for k in range(len(links)) if links[k] < GRIPPER_LINK)


def standing_cups(scene):
    """The cup's axis where it stands: on the shelf before the grasp, on the table after the release."""
    return {"shelf": cup_axis(Scene.pose(scene.cup_pick, R_PICK)),
            "table": cup_axis(Scene.pose(scene.cup_place, R_PLACE))}


def plan_free(scene, q_a, q_b, holding, seed, cup_collides):
    """Chapters 05 and 06: RRT-Connect from q_a to q_b, then shortcut and smooth. With ``holding``, every check also
    asks ``cup_collides(scene, q)``: the cup is part of the robot. Like the referee, it keeps the arm out of the cup,
    held or standing (where it stands on the shelf and on the table both count: it is in one of them)."""
    standing = list(standing_cups(scene).values())

    class Space:
        def __init__(self, space):
            self._space = space

        def is_valid(self, q):
            if not self._space.is_valid(q):
                return False
            if holding:
                return not cup_collides(scene, q) and not cup_hits_arm(scene.robot, q, cup_axis(scene.robot.fk(q)))
            return not any(cup_hits_arm(scene.robot, q, axis) for axis in standing)

        def __getattr__(self, name):
            return getattr(self._space, name)

    def hit(q):
        return not space.is_valid(q)

    space = Space(scene.space)
    path = ScratchPlanner(space, "RRT-Connect", seed=seed).plan(q_a, q_b, timeout=10.0)
    if path is None:
        raise RuntimeError(f"no path from {np.round(q_a, 2)} to {np.round(q_b, 2)}")
    short = shortcut_smoothing(path, collision_check=hit, max_iterations=300, rng=scene.shortcuts)
    return smooth_path(short, collision_check=hit, shortcut_iterations=0, joint_limits=scene.robot.joint_limits())


@dataclass
class Scene:
    """Everything an entry needs.

    ``space`` checks the ARM only (joint limits, the shelf, the table, the floor, itself). Carrying the cup is your
    job: see ``cup_collides`` in my_capstone.py. The referee also keeps the arm out of the cup, standing or held:
    ``cup_hits_arm`` asks the same question, and ``plan_free`` already does.
    """

    seed: int
    robot: UR5RobotModel
    space: JointStateSpace
    ik: URKinematics
    shapes: tuple
    cup_pick: np.ndarray              # the cup's centre on the shelf: where the tool point goes to grasp it
    cup_place: np.ndarray             # where the cup's centre goes on the side table
    home: np.ndarray = field(default_factory=lambda: HOME.copy())
    R_pick: np.ndarray = field(default_factory=lambda: R_PICK.copy())
    R_place: np.ndarray = field(default_factory=lambda: R_PLACE.copy())
    approach: float = APPROACH
    lift: float = LIFT
    cup_radius: float = CUP_RADIUS
    cup_height: float = CUP_HEIGHT
    # Where plan_free's shortcuts draw their random pairs. RandomState(seed) makes the picks the global generator,
    # seeded with the scene seed, used to make: the par on docs/capstone.md.
    shortcuts: object = field(default=None, repr=False)

    def __post_init__(self):
        if self.shortcuts is None:
            self.shortcuts = np.random.RandomState(self.seed)

    @staticmethod
    def pose(p, R):
        """A 4x4 tool pose from a position and a rotation matrix."""
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = R, p
        return T


def make_scene(seed=PUBLIC_SEED):
    """The capstone scene. Seed 0 is the public one; other seeds move the cup along the board (up to 6 cm) and its
    place along the table (up to 5 cm), so a path recorded in advance doesn't carry over."""
    rng = np.random.default_rng(seed)
    dy = float(rng.uniform(-0.06, 0.06)) if seed else 0.0
    dx = float(rng.uniform(-0.05, 0.05)) if seed else 0.0
    shapes = SHELF + (SIDE_TABLE,)
    robot = UR5RobotModel()
    robot.set_collision_manager(ShapeCollisionManager(robot, list(shapes)))
    return Scene(seed=seed, robot=robot, space=JointStateSpace(robot), ik=URKinematics(robot.kinematics),
                 shapes=shapes, cup_pick=np.array([0.62, dy, BOARD_TOP + GAP + CUP_HEIGHT / 2]),
                 cup_place=np.array([dx, 0.60, 0.20 + GAP + CUP_HEIGHT / 2]))


def _reached(robot, q, p, R):
    T = robot.fk(q)
    angle = np.degrees(np.arccos(np.clip((np.trace(T[:3, :3].T @ R) - 1) / 2, -1, 1)))
    return np.linalg.norm(T[:3, 3] - p) * 1000 <= REACHED_MM and angle <= REACHED_DEG


def _tilt_deg(robot, q):
    """How far the held cup (the tool's z axis) leans from vertical [deg]."""
    return float(np.degrees(np.arccos(np.clip(robot.fk(q)[2, 2], -1, 1))))


def _invalid(problem):
    return {"problem": problem, "duration": None, "tracking": None, "tilt": None}


def _segments(segments):
    """The entry as [(name, [q, ...], holding)], or a problem string."""
    try:
        out = [(str(name), [np.asarray(q, dtype=float) for q in path], bool(holding))
               for name, path, holding in segments]
    except (TypeError, ValueError):
        return "pick_and_place must return a list of (name, joint_path, holding) tuples"
    if not out:
        return "pick_and_place returned no segments"
    for name, path, _ in out:
        if not path or any(q.shape != (6,) or not np.all(np.isfinite(q)) for q in path):
            return f"'{name}': every configuration must be 6 finite joint angles"
    return out


def referee(segments, seed=PUBLIC_SEED):
    """Referee an entry's segments ``[(name, joint_path, holding), ...]`` on the scene with this seed.

    Returns ``{"problem", "duration", "tracking", "tilt"}``: problem is None for a valid entry; then the trajectory
    duration [s], the worst tracking error [deg] and the most the held cup leans [deg]."""
    scene = make_scene(seed)                          # a fresh scene: nothing the entry did carries over
    robot, shapes = scene.robot, scene.shapes
    segments = _segments(segments)
    if isinstance(segments, str):
        return _invalid(segments)
    if not np.allclose(segments[0][1][0], HOME, atol=1e-6):
        return _invalid("the entry must start at HOME")
    for (name_a, a, _), (name_b, b, _) in zip(segments, segments[1:]):
        if not np.allclose(a[-1], b[0], atol=1e-6):
            return _invalid(f"segments must join up: '{name_a}' ends where '{name_b}' doesn't start")
    held = [holding for _, _, holding in segments]
    if True not in held:
        return _invalid("the cup is never picked up (no segment has holding=True)")
    first, last = held.index(True), len(held) - 1 - held[::-1].index(True)
    if first == 0 or last == len(held) - 1:
        return _invalid("start and end with the gripper open (holding=False)")
    if False in held[first:last + 1]:
        return _invalid("the cup is dropped in mid-air")
    if not _reached(robot, segments[first][1][0], scene.cup_pick, R_PICK):
        return _invalid("the gripper is not at the cup (1 mm, 1 degree) when it closes")
    if not _reached(robot, segments[last][1][-1], scene.cup_place, R_PLACE):
        return _invalid("the cup is not at its place on the table (1 mm, 1 degree) when the gripper opens")

    # Where the cup is during each segment: on the shelf, in the gripper, or on the table.
    standing = standing_cups(scene)
    phases = ["shelf" if i < first else "held" if i <= last else "table" for i in range(len(segments))]
    notes = {"held": " (the cup counts: it is held)", "shelf": " (the cup standing on the shelf counts)",
             "table": " (the cup standing on the table counts)"}

    def valid(q, phase):
        if not scene.space.is_valid(q):
            return False
        if phase == "held":
            return cup_clearance(robot, shapes, q) > 0 and not cup_hits_arm(robot, q, cup_axis(robot.fk(q)))
        return not cup_hits_arm(robot, q, standing[phase])

    for (name, path, _holding), phase in zip(segments, phases):
        for a, b in zip(path, path[1:]):
            for s in np.linspace(0.0, 1.0, max(2, int(np.ceil(np.abs(b - a).max() / EDGE_STEP)) + 1)):
                q = a + s * (b - a)
                if not valid(q, phase):                       # is_valid checks the joint limits too
                    return _invalid(f"'{name}': collision or joint limit near {np.round(q, 2).tolist()}" + notes[phase])

    demo10 = importlib.import_module("demos.10_tracking_controller")
    v, a = V_MAX, A_MAX
    total, worst, tilt = 0.0, 0.0, 0.0
    for (name, path, holding), phase in zip(segments, phases):
        path = [q for i, q in enumerate(path) if i == 0 or np.abs(q - path[i - 1]).max() > 1e-9]
        if len(path) < 2:
            continue                                  # a grasp or a release: no motion
        # The curve TOPP-RA times is fitted near the checked path: check it too, or time the path itself.
        def invalid(x, phase=phase):
            return not valid(x, phase)

        duration = ToppraTimeParameterizer(v, a, collision_check=invalid).compute(path)[0][-1]
        t, q = ToppraTimeParameterizer(v, a, n_samples=int(round(duration / demo10.DT)) + 1,
                                       collision_check=invalid).compute(path)
        actual = demo10.simulate(*demo10.what_the_controller_receives(t, q, 0.0, 0.0), feedforward=True,
                                 model_error=0.1)
        every = max(1, len(actual) // TRACKED_SAMPLES)
        if not all(valid(x, phase) for x in actual[::every]):
            return _invalid(f"'{name}': the TRACKED motion collides (the plan passes too close to an obstacle)")
        total += float(t[-1])
        worst = max(worst, float(np.degrees(np.abs(actual - q).max())))
        if holding:
            tilt = max(tilt, max(_tilt_deg(robot, x) for x in q[::every]))
    return {"problem": None, "duration": total, "tracking": worst, "tilt": tilt}


def run(pick_and_place, seed=PUBLIC_SEED):
    """Run an entry on one scene, counting its collision checks, then referee what it returns."""
    scene = make_scene(seed)
    seed_global_rngs(seed)
    with counting_collision_checks() as count:
        try:
            segments = pick_and_place(scene)
        except NotImplementedError as error:
            return {**_invalid(f"not started yet: {error}"), "checks": None}
        except Exception as error:                    # an entry's own bug: report it, don't crash the referee
            return {**_invalid(f"pick_and_place raised {type(error).__name__}: {error}"), "checks": None}
    return {**referee(segments, seed), "checks": count[0]}


CAPSTONE = (  # name, scoreboard label, unit, scorer, which value, decimals: the same table as challenges.CHALLENGES
    ("capstone-duration", "duration [s]", "s", "capstone", "duration", 2),
    ("capstone-checks", "collision checks", "collision checks", "capstone", "checks", 0),
    ("capstone-tracking", "worst tracking [deg]", "deg", "capstone", "tracking", 3),
    ("capstone-cup-tilt", "cup tilt [deg]", "deg", "capstone", "tilt", 1),
)


def score(entry, seeds=DEFAULT_SEEDS):
    """Score a module with ``pick_and_place`` on every seed: ``{name: {"score", "per_seed", "problem"}}``."""
    return median_results(CAPSTONE, {"capstone": [run(entry.pick_and_place, s) for s in seeds]}, seeds)


def no_spill(result):
    """The badge: valid, and the held cup within NO_SPILL_DEG of upright on every scene."""
    tilts = result["capstone-cup-tilt"]["per_seed"]
    return result["capstone-cup-tilt"]["problem"] is None and max(tilts) <= NO_SPILL_DEG
