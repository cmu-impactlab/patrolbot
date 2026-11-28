"""Test physical covariance validation and the separate degenerate override."""

import ast
import math
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock

from patrolbot_bridge.pose_innovation import valid_planar_covariance
from patrolbot_dock_manager.contracts import localization_position_limit, planar_covariance_usable
import pytest


@pytest.fixture
def manager():
    source = Path(__file__).parents[1] / 'patrolbot_dock_manager/dock_manager.py'
    tree = ast.parse(source.read_text())
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef)
               and n.name == 'DockManager')
    cls.bases = []
    methods = {'_localization_health', '_degenerate_localization_override_engaged'}
    cls.body = [n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name in methods]
    namespace = dict(math=math, planar_covariance_usable=planar_covariance_usable,
                     valid_planar_covariance=valid_planar_covariance,
                     localization_position_limit=localization_position_limit)
    exec(compile(ast.Module(body=[cls], type_ignores=[]), str(source), 'exec'), namespace)
    instance = namespace['DockManager']()
    instance.params = dict(allow_degenerate_localization=False, dock_pose_configured=False,
                           max_position_variance=0.25, docked_max_position_variance=0.65,
                           max_yaw_variance=0.25)
    instance.get_parameter = lambda name: NS(value=instance.params[name])
    instance.get_logger = Mock()
    return instance


def pose():
    covariance = [0.0] * 36
    for i in (0, 7, 35):
        covariance[i] = 0.01
    return NS(pose=NS(covariance=covariance,
                      pose=NS(position=NS(x=0.0, y=0.0), orientation=NS(z=0.0, w=1.0))))


@pytest.mark.parametrize('override', [False, True])
@pytest.mark.parametrize('invalid', ['asymmetric', 'pair-minor', 'determinant', 'nonfinite'])
def test_invalid_offdiagonal_rejected_independently_of_override(manager, override, invalid):
    message = pose()
    c = message.pose.covariance
    if invalid == 'asymmetric':
        c[1] = 0.001
    elif invalid == 'pair-minor':
        c[1] = c[6] = 0.02
    elif invalid == 'determinant':
        # Pairwise minors pass; the full planar determinant is negative.
        c[1] = c[6] = c[5] = c[30] = 0.009
        c[11] = c[31] = -0.009
    else:
        c[1] = c[6] = float('nan')
    manager.params['allow_degenerate_localization'] = override
    assert not valid_planar_covariance(c)
    assert manager._localization_health(message) == (False, False)
    assert not manager._degenerate_localization_override_engaged(message)
    manager.get_logger().warning.assert_not_called()


@pytest.mark.parametrize('override', [False, True])
def test_physical_correlations_remain_usable(manager, override):
    message = pose()
    message.pose.covariance[1] = message.pose.covariance[6] = 0.005
    manager.params['allow_degenerate_localization'] = override
    assert valid_planar_covariance(message.pose.covariance)
    assert manager._localization_health(message) == (True, False)
    assert not manager._degenerate_localization_override_engaged(message)


@pytest.mark.parametrize('index', [0, 7, 35])
@pytest.mark.parametrize('override', [False, True])
def test_physical_covariance_still_obeys_existing_limits(manager, index, override):
    message = pose()
    manager.params['allow_degenerate_localization'] = override
    message.pose.covariance[index] = 0.25
    assert manager._localization_health(message) == (True, False)
    message.pose.covariance[index] = 0.250001
    assert valid_planar_covariance(message.pose.covariance)
    assert manager._localization_health(message) == (False, False)
    assert not manager._degenerate_localization_override_engaged(message)


@pytest.mark.parametrize('diagonal', [
    (0.0, 0.01, 0.01),
    (8.253264e-10, -6.219768e-10, -6.128431e-14),
    (-7.861393e-10, 1.860600e-07, 4.660659e-07),
])
@pytest.mark.parametrize('override', [False, True])
def test_genuine_degenerate_diagonal_keeps_explicit_override(manager, diagonal, override):
    message = pose()
    for i, value in zip((0, 7, 35), diagonal):
        message.pose.covariance[i] = value
    manager.params['allow_degenerate_localization'] = override
    assert not valid_planar_covariance(message.pose.covariance)
    assert manager._localization_health(message) == (override, False)
    assert manager._degenerate_localization_override_engaged(message) is override


@pytest.mark.parametrize('bad', [float('nan'), float('inf'), float('-inf')])
def test_override_never_accepts_nonfinite_diagonal(manager, bad):
    message = pose()
    message.pose.covariance[0] = bad
    manager.params['allow_degenerate_localization'] = True
    assert not valid_planar_covariance(message.pose.covariance)
    assert manager._localization_health(message) == (False, False)
    assert not manager._degenerate_localization_override_engaged(message)
