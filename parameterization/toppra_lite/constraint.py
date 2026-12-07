"""The two constraints the course uses, as in toppra."""
import enum

import numpy as np


class DiscretizationType(enum.Enum):
    Collocation = 0     # the acceleration limit holds at each gridpoint
    Interpolation = 1   # ... and also at the next one, reached with the same s-acceleration (toppra's default)


class JointVelocityConstraint:
    def __init__(self, vlim):
        self.limit = np.abs(np.asarray(vlim, dtype=float))


class JointAccelerationConstraint:
    def __init__(self, alim, discretization_scheme=DiscretizationType.Interpolation):
        self.limit = np.abs(np.asarray(alim, dtype=float))
        self.discretization_scheme = discretization_scheme
