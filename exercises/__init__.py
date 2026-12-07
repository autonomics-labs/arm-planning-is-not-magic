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
    "A1": "a1_trajectory_optimization",  # optional appendix
}


def use_solutions() -> bool:
    """True when checks should run against the reference solutions (CI does this)."""
    return os.environ.get("EXERCISES_SOLUTIONS") == "1"


def load(name: str):
    """Import a learner module by chapter number ("05") or module name ("my_challenges").

    Returns the reference solution instead when EXERCISES_SOLUTIONS=1.
    """
    module = CHAPTERS.get(name, name)
    package = "exercises.solutions" if use_solutions() else "exercises"
    return importlib.import_module(f"{package}.{module}")
