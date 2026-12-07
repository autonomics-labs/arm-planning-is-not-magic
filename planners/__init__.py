"""Sampling-based motion planners: readable from-scratch NumPy and OMPL wrappers.

From-scratch planners (no OMPL required, built directly on ``JointStateSpace``):
- ``rrt``, ``rrt_connect``, ``rrt_star``, ``prm``
- ``ScratchPlanner``, ``SCRATCH_PLANNERS``

Production OMPL planners (when ``ompl`` is installed, in ``PLANNERS``):
- ``OMPLPlanner``, ``PLANNERS`` (``"RRT"``, ``"RRT-Connect"``, ``"RRT*"``,
  ``"PRM"``, ``"KPIECE1"``, ``"BKPIECE1"``)
"""

from planners.benchmark import benchmark, print_comparison_table
from planners.scratch import (
    SCRATCH_PLANNERS,
    ScratchPlanner,
    Tree,
    compute_path_length,
    prm,
    rrt,
    rrt_connect,
    rrt_star,
)

__all__ = [
    "SCRATCH_PLANNERS",
    "ScratchPlanner",
    "Tree",
    "benchmark",
    "compute_path_length",
    "print_comparison_table",
    "prm",
    "rrt",
    "rrt_connect",
    "rrt_star",
]

try:
    from planners.ompl import PLANNERS, OMPLPlanner  # noqa: F401

    OMPL_AVAILABLE = True
    __all__.extend(["OMPLPlanner", "PLANNERS"])
except ImportError:
    OMPL_AVAILABLE = False
