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
