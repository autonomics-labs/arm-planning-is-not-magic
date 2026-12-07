"""Guards for the exercises package (the reference solutions themselves run in CI's `exercises` job)."""

import importlib
import inspect

import pytest

from exercises import CHAPTERS


@pytest.mark.parametrize("module", [*CHAPTERS.values(), "my_challenges", "my_capstone"])
def test_solutions_match_the_learner_files_api(module):
    learner = importlib.import_module(f"exercises.{module}")
    solution = importlib.import_module(f"exercises.solutions.{module}")
    for name, func in inspect.getmembers(learner, inspect.isfunction):
        if func.__module__ == learner.__name__:
            assert hasattr(solution, name), f"solutions/{module}.py is missing {name}()"
            assert inspect.signature(getattr(solution, name)) == inspect.signature(func)


@pytest.mark.parametrize("module", [*CHAPTERS.values(), "my_capstone"])
def test_learner_files_are_still_unsolved(module):
    """Nobody should commit a solved exercise by accident: every learner file keeps its TODO."""
    source = inspect.getsource(importlib.import_module(f"exercises.{module}"))
    assert "raise NotImplementedError" in source
