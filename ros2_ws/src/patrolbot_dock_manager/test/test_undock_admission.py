"""Execute standard Undock admission before reservation, without ROS/DDS."""

import ast
from pathlib import Path
import threading
from types import SimpleNamespace as NS
from unittest.mock import Mock

from patrolbot_dock_manager.contracts import DOCK_DOCKED_CONFIRMED, validate_goal
import pytest


@pytest.fixture
def admission():
    source = Path(__file__).parents[1] / 'patrolbot_dock_manager/dock_manager.py'
    tree = ast.parse(source.read_text())
    manager = next(n for n in tree.body if isinstance(n, ast.ClassDef)
                   and n.name == 'DockManager')
    method = next(n for n in manager.body if isinstance(n, ast.FunctionDef)
                  and n.name == '_goal_callback')
    namespace = dict(validate_goal=validate_goal,
                     DOCK_DOCKED_CONFIRMED=DOCK_DOCKED_CONFIRMED,
                     GoalResponse=NS(ACCEPT='accept', REJECT='reject'))
    exec(compile(ast.Module(body=[method], type_ignores=[]), str(source), 'exec'), namespace)
    return namespace['_goal_callback']


@pytest.fixture
def manager():
    return NS(
        _snapshot=Mock(return_value=NS(hardware_state_valid=True, charge_state_valid=True,
                                       charge_state=2, dock_state_valid=True,
                                       dock_state=DOCK_DOCKED_CONFIRMED)),
        get_parameter=Mock(return_value=NS(value='dock')),
        get_logger=Mock(), _goal_lock=threading.Lock(), _goal_reserved=False,
    )


def request(validation_mode=False):
    return NS(operator_authorized=True, dock_id='dock', reverse_distance=0.10,
              reverse_speed=0.05, validation_mode=validation_mode)


@pytest.mark.parametrize('field', ['reverse_distance', 'reverse_speed'])
@pytest.mark.parametrize('bad', [float('nan'), float('inf'), float('-inf')])
@pytest.mark.parametrize('validation_mode', [False, True])
def test_nonfinite_rejection_leaves_reservation_free(
    admission, manager, field, bad, validation_mode,
):
    goal = request(validation_mode)
    setattr(goal, field, bad)
    assert admission(manager, goal) == 'reject'
    assert not manager._goal_reserved
    assert not manager._goal_lock.locked()
    manager.get_logger().error.assert_called_once()
    # A valid request can immediately reserve the same manager.
    assert admission(manager, request(validation_mode)) == 'accept'
    assert manager._goal_reserved


@pytest.mark.parametrize('validation_mode', [False, True])
def test_valid_wire_boundaries_reserve_once(admission, manager, validation_mode):
    import struct

    goal = request(validation_mode)
    distance, speed = (0.10, 0.05) if validation_mode else (0.70, 0.10)
    goal.reverse_distance = struct.unpack('f', struct.pack('f', distance))[0]
    goal.reverse_speed = struct.unpack('f', struct.pack('f', speed))[0]
    assert admission(manager, goal) == 'accept'
    assert manager._goal_reserved
    assert admission(manager, goal) == 'reject'
