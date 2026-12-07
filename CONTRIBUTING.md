# Contributing

## Setup

```bash
pip install -e ".[dev]"
pre-commit install
```

`[dev]` installs the test tools, OMPL, Meshcat, the notebook tooling and the linters. CI runs the same
pre-commit hooks on every file, so a clean `pre-commit run --all-files` means lint will pass.

By participating you agree to follow the [Code of Conduct](CODE_OF_CONDUCT.md).

## Running Tests

Quick run (no OMPL required):

```bash
pytest tests/ -m "not ompl"
```

Full suite, including OMPL tests (`[dev]` already includes OMPL through `[all]`; see `docs/00_setup.md`):

```bash
pytest tests/
```

## Changelog and Releases

Every pull request adds one bullet per change under `## [Unreleased]` in `CHANGELOG.md`.

A release is part of a pull request too: CI never pushes to `master`.

1. Tick exactly one box under **Release** in the PR description: `none`, `patch`, `minor` or `major`.
2. For `patch`, `minor` or `major`, run this in your branch and commit the two changed files:

   ```bash
   python .github/scripts/release.py bump minor   # or patch / major
   ```

   It sets the version in `pyproject.toml` and moves the `[Unreleased]` entries into a new `## [X.Y.Z] - date` section.
3. The `release-check` job fails if the box, the version and the changelog section disagree.
4. After the merge, when CI passes on `master`, the Post-Merge workflow creates the tag `vX.Y.Z` and a GitHub Release
   (sdist, wheel, and that changelog section as notes).

If two PRs bump the version at the same time, the second gets a merge conflict on the version line. Rebase it and run
`bump` again.

## How to Add a New Planner

1. Add one entry mapping a display name to the OMPL class in `PLANNERS` in `planners/ompl.py`.
2. Optionally add tuning (`goal_bias`, `default_range`, `objective`) under the same name in `_PLANNER_TUNING`.
3. That's it: `OMPLPlanner(state_space, "BIT*")` and `demos/03_compare_planners.py` pick it up automatically.

```python
PLANNERS: Dict[str, Any] = {
    ...
    "BIT*": og.BITstar,
}
```

## How to Add a New Collision Shape

1. Subclass `CollisionShape`, implement `check_point(point)` and `get_type()`.
2. See `Box`, `Sphere`, `Cylinder` in `core/collision_manager.py` for reference.

```python
class Capsule(CollisionShape):
    def check_point(self, point: np.ndarray) -> bool:
        ...

    def get_type(self) -> str:
        return "capsule"
```

## Code Style

- Formatter/linter: [ruff](https://docs.astral.sh/ruff/)
- Line length: 100
- Run `ruff check --fix .` before committing, or let the pre-commit hook handle it.

## Documentation

Every major new concept should have a matching doc in `docs/`. Follow the existing numbered format (e.g. `docs/12_my_concept.md`) and include an **Exercises** section at the end.
