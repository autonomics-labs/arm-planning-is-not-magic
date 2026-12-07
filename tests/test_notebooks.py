"""Keep notebook collision geometry and committed GitHub renders trustworthy."""

import ast
import json
from pathlib import Path

import numpy as np
import pytest

NOTEBOOKS = Path(__file__).resolve().parents[1] / 'notebooks'


@pytest.fixture(scope='module')
def arm_geometry():
    notebook = json.loads((NOTEBOOKS / '01_configuration_space.ipynb').read_text())
    namespace = {'np': np, 'L1': 1., 'L2': .8}
    for cell in notebook['cells']:
        source = ''.join(cell['source'])
        if cell['cell_type'] != 'code' or not source.startswith(('def ', '# Define')):
            continue
        tree = ast.parse(source)
        definitions = [node for node in tree.body if isinstance(node, ast.FunctionDef)]
        exec(compile(ast.Module(body=definitions, type_ignores=[]), str(NOTEBOOKS), 'exec'), namespace)
    return namespace


@pytest.mark.parametrize('center', [[.5, 0.], [1.4, 0.]])
def test_notebook_detects_first_or_second_link_with_tip_outside(arm_geometry, center):
    tip = np.array(arm_geometry['fk_2dof'](0., 0.))
    assert np.linalg.norm(tip-center) > .1
    assert arm_geometry['arm_in_collision'](0., 0., np.array(center), .1)


def test_notebook_collision_includes_tangency_and_zero_length_segments(arm_geometry):
    check = arm_geometry['segment_touches_disk']
    assert check(np.array([0., 0.]), np.array([1., 0.]), np.array([.5, .1]), .1)
    assert not check(np.array([0., 0.]), np.array([1., 0.]), np.array([.5, .101]), .1)
    assert check(np.zeros(2), np.zeros(2), np.zeros(2), .1)
    assert not check(np.zeros(2), np.zeros(2), np.ones(2), .1)


def test_notebook_link_collision_grid_contains_more_than_tip_only(arm_geometry):
    theta1, theta2 = np.meshgrid(np.linspace(-np.pi, np.pi, 50), np.linspace(-np.pi, np.pi, 50))
    center, radius = np.array([1.2, .5]), .3
    tip = np.stack(arm_geometry['fk_2dof'](theta1, theta2), axis=-1)
    tip_only = np.linalg.norm(tip-center, axis=-1) <= radius
    links = arm_geometry['arm_in_collision'](theta1, theta2, center, radius)
    assert np.all(links[tip_only])
    assert np.count_nonzero(links & ~tip_only) > 0


@pytest.mark.parametrize('path', sorted(NOTEBOOKS.glob('*.ipynb')), ids=lambda p: p.stem)
def test_notebooks_commit_successful_execution_and_plot_outputs(path):
    cells = json.loads(path.read_text())['cells']
    code = [c for c in cells if c['cell_type'] == 'code']
    assert [c['execution_count'] for c in code] == list(range(1, len(code)+1))
    outputs = [output for cell in code for output in cell.get('outputs', [])]
    assert not any(output['output_type'] == 'error' for output in outputs)
    assert any('image/png' in output.get('data', {}) for output in outputs)
