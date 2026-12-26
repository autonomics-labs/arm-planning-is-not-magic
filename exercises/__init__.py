"""Auto-checked exercises: you write a small function, the checks tell you if it's right.

Each chapter has one file to edit, e.g. ``exercises/ch05_sampling_based_planning.py``.
Replace each ``raise NotImplementedError`` with your code, then run, from the repo root:

    python -m exercises list          # what there is to do
    python -m exercises check 05      # check chapter 05 (or: pytest exercises/checks/test_ch05.py)
    python -m exercises check all     # check everything
    python -m exercises challenge     # score your challenge entries against the repo's own code

Stuck? The failing check prints a hint. Reference solutions live in
``exercises/solutions/``. Try first: you learn far more from a failing check than
from reading an answer.
"""

import importlib
import os

CHAPTERS = {
    "01": "ch01_configuration_space",
    "02": "ch02_forward_kinematics",
    "03": "ch03_ik_vs_planning",
    "04": "ch04_collision_checking",
    "05": "ch05_sampling_based_planning",
    "06": "ch06_path_smoothing",
    "07": "ch07_path_vs_trajectory",
    "08": "ch08_toppra",
    "09": "ch09_ruckig_vs_toppra",
    "10": "ch10_controllers_and_execution",
    "11": "ch11_constrained_motion",  # optional chapter
    "13": "ch13_informed_rrt_star",  # optional chapter (advanced track)
    "14": "ch14_optimization_planning",  # advanced track
    "A1": "a1_trajectory_optimization",  # optional appendix
    "15": "ch15_production_speed",  # advanced track
    "A5": "a5_bring_your_own_arm",  # optional appendix
}


def use_solutions() -> bool:
    """True when checks should run against the reference solutions (CI does this)."""
    return os.environ.get("EXERCISES_SOLUTIONS") == "1"


def class_seed() -> int:
    """Which variant of the checks' random inputs to use: 0 (the default) is the public one. An instructor picks
    another at grading time (``check NN --class-seed N``, or EXERCISES_CLASS_SEED), as the challenges' scene seeds do."""
    return parse_class_seed(os.environ.get("EXERCISES_CLASS_SEED") or "0")


_FROZEN_CLASS_SEED = None


def freeze_class_seed(frozen: bool = True) -> int:
    """For one run of the checks: read the class seed before any exercise file is imported, and use that value until
    the run ends (the checks' conftest calls this at the start and with frozen=False at the end). Code in an exercise
    file that sets EXERCISES_CLASS_SEED can't switch its own checks back to the public inputs. (Code in the same process
    can still reach this module; the grader flags any submission that mentions the class seed, as EXERCISES_SOLUTIONS.)"""
    global _FROZEN_CLASS_SEED
    _FROZEN_CLASS_SEED = class_seed() if frozen else None
    return _FROZEN_CLASS_SEED or 0


def parse_class_seed(text: str) -> int:
    """A class seed is a whole number >= 0 (NumPy rejects negative seeds, so -3 would fail even the reference)."""
    if not str(text).isascii() or not str(text).isdigit():
        raise ValueError(f"a class seed is a whole number >= 0, not {text!r}")
    return int(text)


def check_rng(public_seed: int):
    """The random inputs of a check that tests against many of them. Class seed 0 gives today's generator
    (``default_rng(public_seed)``), so the public checks never change; any other class seed gives a variant that is
    the same on every machine, the challenges' convention (exercises/challenges.py: scene)."""
    import numpy as np

    seed = _FROZEN_CLASS_SEED if _FROZEN_CLASS_SEED is not None else class_seed()
    return np.random.default_rng(public_seed if seed == 0 else [seed, public_seed])


def load(name: str):
    """Import a learner module by chapter number ("05") or module name ("my_challenges").

    Returns the reference solution instead when EXERCISES_SOLUTIONS=1.
    """
    module = CHAPTERS.get(name, name)
    package = "exercises.solutions" if use_solutions() else "exercises"
    return importlib.import_module(f"{package}.{module}")
