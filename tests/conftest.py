import os

# One BLAS thread per test process, set before NumPy loads. CI runs two xdist workers on a small runner, and
# scipy's least_squares (TrajOpt-lite, figure 14) does a dense SVD every iteration: with every worker
# starting a full set of BLAS threads they fight for the cores and the SVD turns several times slower.
for _name in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_name, "1")

import pytest  # noqa: E402

try:
    from hypothesis import HealthCheck, settings
except ImportError:          # the property tests skip themselves without hypothesis
    settings = None

if settings is not None:
    # Hypothesis profiles for tests/test_properties_*.py; pick one with HYPOTHESIS_PROFILE.
    # "ci" (the default): the same examples on every run and every machine, no per-example
    # deadline (shared CI runners are slow and jittery), no example database on disk.
    settings.register_profile("ci", derandomize=True, deadline=None, database=None,
                              print_blob=True, suppress_health_check=[HealthCheck.too_slow])
    # "explore": fresh random examples on every run, to hunt for new bugs locally;
    # failures are saved in .hypothesis/ and replayed first next time.
    settings.register_profile("explore", deadline=None,
                              suppress_health_check=[HealthCheck.too_slow])
    settings.load_profile(os.environ.get("HYPOTHESIS_PROFILE", "ci"))


def pytest_configure(config):
    config.addinivalue_line("markers", "ompl: tests requiring OMPL Python bindings")
    config.addinivalue_line("markers", "slow: tests that take more than 1 second")


def pytest_collection_modifyitems(config, items):
    try:
        from ompl import base  # noqa
    except ImportError:
        skip_ompl = pytest.mark.skip(reason="OMPL not installed")
        for item in items:
            if "ompl" in item.keywords:
                item.add_marker(skip_ompl)
