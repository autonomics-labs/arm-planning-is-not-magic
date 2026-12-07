"""TOPP-RA users don't import Ruckig: it loads only when RuckigTimeParameterizer is used (#D4)."""

import subprocess
import sys


def _ruckig_loaded_after(statement: str) -> bool:
    # A fresh interpreter, so modules imported by other tests can't hide the answer.
    code = f"{statement}; import sys; print('ruckig' in sys.modules)"
    return subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, check=True).stdout.strip() == "True"


def test_timing_with_toppra_does_not_import_ruckig():
    assert not _ruckig_loaded_after("import parameterization")
    assert not _ruckig_loaded_after("from parameterization import ToppraTimeParameterizer")
    assert not _ruckig_loaded_after("import parameterization.toppra_parameterization")


def test_ruckig_is_still_importable_from_the_package():
    assert _ruckig_loaded_after("from parameterization import RuckigTimeParameterizer")
    assert _ruckig_loaded_after("import parameterization; parameterization.RuckigTimeParameterizer")
