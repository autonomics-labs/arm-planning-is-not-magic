"""The one place that warns about names deprecated in 1.1.0 and removed in 2.0.0 (see docs/migration-2.0.md).

``FutureWarning``, not ``DeprecationWarning``: Python's default filters hide a DeprecationWarning unless it comes from
``__main__``, so a learner whose old call sits in a module their script imports would see nothing until 2.0.0 broke
it. Python's documentation recommends FutureWarning for deprecations aimed at end users, and it is shown by default.
"""

import warnings

MIGRATION_URL = "https://autonomics-labs.github.io/arm-planning-is-not-magic/migration-2.0/"


def deprecated(old: str, instead: str, stacklevel: int = 3) -> None:
    """Warn that ``old`` is removed in 2.0.0, naming its replacement ``instead`` and the migration page.

    The default ``stacklevel`` points at the caller of the function (or the import line) that calls this, which is
    where the learner's code needs to change.
    """
    warnings.warn(f"{old} is deprecated and will be removed in 2.0.0; use {instead}. See {MIGRATION_URL}",
                  FutureWarning, stacklevel=stacklevel)
