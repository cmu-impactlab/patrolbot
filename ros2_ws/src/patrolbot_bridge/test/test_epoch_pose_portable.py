"""Execute the production AMCL pose timestamp gate without ROS/DDS."""

import ast
import math
from pathlib import Path
import threading
import time
from types import SimpleNamespace as NS
from unittest.mock import Mock

from patrolbot_bridge.epoch_recovery import EpochRecovery
from patrolbot_bridge.pose_innovation import innovation, propagate, valid_planar_covariance
import pytest


@pytest.mark.parametrize('age_ns', [-1, 0, 1_000_000_000, 1_000_000_001])
def test_pose_timestamp_diagnostic_and_unchanged_age_limits(age_ns):
    source = Path(__file__).parents[1] / 'patrolbot_bridge/epoch_runtime.py'
    tree = ast.parse(source.read_text())
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef)
               and n.name == 'EpochRuntime')
    method = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == 'pose')
    namespace = dict(math=math, time=time, EpochRecovery=EpochRecovery,
                     innovation=innovation, propagate=propagate,
                     valid_planar_covariance=valid_planar_covariance)
    exec(compile(ast.Module(body=[method], type_ignores=[]), str(source), 'exec'), namespace)
    stamp = 2_000_000_000
    node = NS(_lidar_ready=lambda: True, _pose_lock=threading.Lock(), _vx=0.0, _vth=0.0,
              get_clock=lambda: NS(now=lambda: NS(nanoseconds=stamp + age_ns)))
    runtime = NS(lock=threading.RLock(), undock_hold=False, maps=None, streams_allowed=True,
                 node=node, stamp_ns=lambda message: message.header.stamp,
                 _pose_anchor=((0, 0, 0), 1_000_000_000, 'origin', (0, 0, 0)),
                 recovery=NS(stage=EpochRecovery.READY), guard=NS(epoch='origin'),
                 _odom_history=NS(at=Mock(return_value=(0, 0, 0))),
                 planar_pose=lambda message: (0, 0, 0),
                 _reject_localization=Mock(), _accept_pending_pose=Mock())
    covariance = [0.0] * 36
    for i in (0, 7, 35):
        covariance[i] = 0.01
    message = NS(header=NS(frame_id='map', stamp=stamp),
                 pose=NS(covariance=covariance,
                         pose=NS(position=NS(x=0.0, y=0.0, z=0.0),
                                 orientation=NS(x=0.0, y=0.0, z=0.0, w=1.0))))
    namespace['pose'](runtime, message)
    if 0 <= age_ns <= 1_000_000_000:
        runtime._reject_localization.assert_not_called()
        runtime._accept_pending_pose.assert_called_once_with()
        assert runtime._pending_pose is message
    else:
        runtime._reject_localization.assert_called_once_with(
            'AMCL pose timestamp is stale or future dated')
        runtime._accept_pending_pose.assert_not_called()
        runtime._odom_history.at.assert_not_called()
