"""OMPL-based sampling planners for motion planning.

Available algorithms (in ``PLANNERS``):
- ``"RRT"``: Single-tree RRT (fast baseline)
- ``"RRT-Connect"``: Bidirectional RRT (fastest for most point-to-point problems)
- ``"RRT*"``: Asymptotically optimal RRT with tree rewiring
- ``"PRM"``: Probabilistic Roadmap (multi-query planning)
- ``"KPIECE1"``: Cell-based exploration (narrow passages)
- ``"BKPIECE1"``: Bidirectional cell-based exploration
"""

from planners.ompl import PLANNERS, OMPLPlanner, benchmark, compute_path_length

__all__ = [
    "OMPLPlanner",
    "PLANNERS",
    "benchmark",
    "compute_path_length",
]
