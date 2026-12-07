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

## How to Add an Exercise

Exercises live in `exercises/` (see its README). To add one for chapter NN:

1. Add a function stub to `exercises/chNN_<topic>.py` with a docstring that explains the task and gives a hint,
   ending in `raise NotImplementedError("TODO: implement <name>()")`. Register a new file in `CHAPTERS` in
   `exercises/__init__.py`.
2. Put the same function, solved, in `exercises/solutions/chNN_<topic>.py`.
3. Add checks to `exercises/checks/test_chNN.py`. Load the module with `ex = load("NN")`, and give every assert
   a message that tells the learner what to fix.
4. Run `python -m exercises check NN --solutions`; CI runs the same command for every chapter.

## How to Add a New Planner

1. Add one entry mapping a display name to the OMPL class in `PLANNERS` in `planners/ompl.py`.
2. Optionally add tuning (`goal_bias`, `default_range`, `objective`) under the same name in `_PLANNER_TUNING`.
3. That's it: `OMPLPlanner(state_space, "BIT*")` and `demos/05_compare_planners.py` pick it up automatically.

```python
PLANNERS: Dict[str, Any] = {
    ...
    "BIT*": og.BITstar,
}
```

## How to Add a New Collision Shape

Collision checking asks one question: *is a capsule axis (segment) closer to the shape than the capsule's
radius?* (See `docs/04_collision_checking.md` §4.3.) A new **convex** shape only has to say how far points are:

1. Subclass `CollisionShape` and implement `distance_to_points(points)`: distance from each point
   (array `(..., 3)`) to the solid shape, `0` inside. That is enough. The default `segment_distances`
   searches along each link for the closest point, so a link touched in its middle is still caught.
2. Recommended: implement `bounds()` -> `(lowest corner, highest corner)` of an enclosing box, so the
   broadphase can skip the shape when it is far from the arm.
3. Optional, for speed: override the classmethod `segment_distances(shapes, p1, p2, max_distance)` with an
   exact closed form that handles all shapes of your type at once (see `Sphere` and `Box`).
4. Add a test that compares your distances with dense sampling along random segments (see
   `test_segment_distances_match_dense_sampling` in `tests/test_collision_manager.py`).

```python
class Pole(CollisionShape):
    """Vertical capsule obstacle: a segment from bottom to top, inflated by radius."""

    def __init__(self, bottom, top, radius):
        self.bottom, self.top = np.asarray(bottom, float), np.asarray(top, float)
        self.radius = float(radius)

    def distance_to_points(self, points):
        axis = self.top - self.bottom
        t = np.clip(((points - self.bottom) @ axis) / (axis @ axis), 0.0, 1.0)
        closest = self.bottom + t[..., None] * axis
        return np.maximum(np.linalg.norm(points - closest, axis=-1) - self.radius, 0.0)

    def bounds(self):
        low, high = np.minimum(self.bottom, self.top), np.maximum(self.bottom, self.top)
        return low - self.radius, high + self.radius
```

Do not test only the link end points (`check_point` at each joint): an obstacle touching the middle of a
long link is missed that way.

## Code Style

- Formatter/linter: [ruff](https://docs.astral.sh/ruff/)
- Line length: 100
- Run `ruff check --fix .` before committing, or let the pre-commit hook handle it.

## Documentation

Every major new concept should have a matching doc in `docs/`. Follow the existing numbered format (e.g. `docs/12_my_concept.md`) and include an **Exercises** section at the end.

### Figures and README media

All images are generated from the code, never drawn by hand, so they stay true when the code changes:

- **Course figures** (`docs/figures/*.png`): `python tools/make_figures.py` regenerates them; CI runs
  `python tools/make_figures.py --check` and fails if a figure is stale.
- **README screenshots and hero GIF** (`docs/assets/`): `python tools/capture_readme_media.py` replays the demos in
  Meshcat inside a headless Chromium and captures the real terminal output of the commands the README names.
  It needs `pip install playwright && python -m playwright install chromium` once, takes about a minute, and leaves
  no Meshcat or browser process running. Rerun it when a demo's scene, the planners or a printed table change;
  `--only hero|planners|terminal|controller` redoes one item.
