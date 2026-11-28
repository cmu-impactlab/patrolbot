"""Real bridge parsers and generated ROS types; no sockets or physical devices."""

from functools import partial
from threading import Lock
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

from patrolbot_bridge.bridge_node import PatrolBotBridge
from patrolbot_bridge.lidar_state import LidarState
from patrolbot_bridge.odom_validation import OdomValidator
import pytest
from rclpy.time import Time


@pytest.fixture
def bridge():
    b = NS(
        now=10., _state_lock=Lock(), _pose_lock=Lock(), _lidar=LidarState(),
        _lidar_cutoff=0., _link_connected=True, _dock_state='', _dock_state_at=0.,
        _odom_tf_timeout=.5, _pose_received=False, _odom_tf_stale=False,
        _odom_validator=OdomValidator(max_linear_speed=.30, max_angular_speed=1.20,
                                      expected_period=.05),
        _odom_covariance=Mock(pose_covariance=lambda: [0.] * 36,
                              twist_covariance=lambda: [0.] * 36),
        _epoch=NS(_odom_history=Mock(), guard=NS(epoch='origin')),
        _undock_turn=NS(phase='idle'), _record_odom_rejection=Mock(),
        _broadcast_odom_tf=Mock(), _publish_with_timing=Mock(),
        sonar_pub=object(), odom_pub=object(), scan_pub=object(),
        battery_pub=object(), diag_pub=object(), unfiltered_scan_pub=None,
        SCAN_RANGE_MIN=.05, get_logger=lambda: Mock(),
    )
    b.get_clock = lambda: NS(now=lambda: Time(nanoseconds=round(b.now * 1e9)))
    for name in ('_record_lidar_section', '_record_dock_section', '_publish_sonar',
                 '_publish_battery', '_publish_flags', '_publish_validated_odom'):
        setattr(b, name, partial(getattr(PatrolBotBridge, name), b))
    b._laser_scan_message = PatrolBotBridge._laser_scan_message
    return b


def aux(b, sonar, received_at=None):
    line = (f'AUX:{sonar}|BATT=24,80,0,25|FLAGS=0,0,0,1,0|'
            'DOCK=CLEAR_CONFIRMED,0,IDLE,0,0,4.335,1,0,0,1|LIDAR=READY,1,0')
    with patch('patrolbot_bridge.bridge_node.time.monotonic', return_value=b.now):
        PatrolBotBridge._parse_aux(b, line, received_at=b.now if received_at is None else received_at)
    return [call.args[1] for call in b._publish_with_timing.call_args_list
            if call.args[2] == '/sonar']


def test_continued_aux_odom_scan_cannot_renew_stale_rear(bridge):
    b = bridge
    for age in (0, 200, 400, 500, 501, 700, 1500):
        b.now = 10. + age / 1000.
        b._publish_with_timing.reset_mock()
        with patch('patrolbot_bridge.bridge_node.time.monotonic', return_value=b.now):
            PatrolBotBridge._parse_telemetry_guarded(
                b, 'ODOM:0,0,0,0,0|LASER:1,2,3|LASER_AGE_MS:0', received_at=b.now)
        clouds = aux(b, f'SONAR=|SONAR_AGE_MS={age}')
        topics = [call.args[2] for call in b._publish_with_timing.call_args_list]
        assert all(topic in topics for topic in ('/odom', '/scan', '/battery', '/diagnostics'))
        assert b._rear_sonar_usable  # Same-frame DOCK bool must not authorize sonar.
        if age <= 500:
            assert len(clouds) == 1 and clouds[0].width == 0
            assert Time.from_msg(clouds[0].header.stamp).nanoseconds == 10_000_000_000
        else:
            assert clouds == []
    b._record_odom_rejection.assert_not_called()
    b._publish_with_timing.reset_mock()
    assert aux(b, 'SONAR_AGE_MS=-1') == []  # New server unavailable.
    assert aux(b, 'SONAR=') == []  # Old server cannot prove acquisition.
    assert aux(b, 'SONAR=|SONAR_AGE_MS=0')[0].width == 0  # Fresh-clear recovery.


def test_queue_age_is_preserved_in_cloud_stamp(bridge):
    bridge.now = 10.125
    cloud, = aux(bridge, 'SONAR=-0.3,0|SONAR_AGE_MS=200', received_at=10.)
    assert cloud.width == 1 and cloud.row_step == 12 and len(cloud.data) == 12
    assert Time.from_msg(cloud.header.stamp).nanoseconds == 9_800_000_000
    bridge._publish_with_timing.reset_mock()
    assert aux(bridge, 'SONAR=|SONAR_AGE_MS=400', received_at=10.) == []


@pytest.mark.parametrize('points', ['nan,0', '0,inf', '0', '0,0,0', '0,0;bad', '0,0;'])
def test_malformed_cloud_does_not_publish_partial_or_empty_clear(bridge, points):
    assert aux(bridge, f'SONAR={points}|SONAR_AGE_MS=0') == []
    assert '/battery' in [call.args[2] for call in bridge._publish_with_timing.call_args_list]
