"""Time parameterization for converting paths to trajectories.

This module provides two approaches:
- ToppraTimeParameterizer: Time-optimal (offline, global optimization)
- RuckigTimeParameterizer: Jerk-limited (online, reactive)

Key distinction:
- Path: geometric, q(s) where s in [0,1]
- Trajectory: time-explicit, q(t) with velocity/acceleration constraints
"""

from parameterization.toppra_parameterization import ToppraTimeParameterizer

__all__ = [
    "ToppraTimeParameterizer",
    "RuckigTimeParameterizer",
]


def __getattr__(name):
    # Ruckig is imported on first use, not with the package: code that only times paths with TOPP-RA
    # (most notebooks) never needs it, and a browser Python without a Ruckig build can still run them.
    if name == "RuckigTimeParameterizer":
        from parameterization.ruckig_parameterization import RuckigTimeParameterizer

        return RuckigTimeParameterizer
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")


def __dir__():
    # Lists the lazy name too, so dir() and tab completion still offer it, without importing Ruckig.
    return sorted([*globals(), *__all__])
