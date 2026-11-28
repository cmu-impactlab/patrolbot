"""Network-none Collision Monitor acceptance with continued stale rear AUX."""
import importlib.util
import json
import os
import signal
from pathlib import Path
import tempfile
import threading
import time
from types import SimpleNamespace

assert os.environ.get('PATROLBOT_ISOLATED_TEST') == '1'
assert {p.name for p in Path('/sys/class/net').iterdir()} == {'lo'}
os.environ['PATROLBOT_RUN_INTEGRATION'] = '1'
assert int(os.environ.get('ROS_DOMAIN_ID', '0')) >= 90
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from patrolbot_bridge.bridge_node import PatrolBotBridge
from patrolbot_bridge.lidar_state import LidarState

source = Path('/validation/ros2_ws/src/patrolbot_navigation/test/test_collision_monitor_integration.py')
spec = importlib.util.spec_from_file_location('collision_harness', source)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)
module.PARAMS_FILE = Path(get_package_share_directory('patrolbot_navigation')) / 'config/nav2_params.yaml'
if not os.environ.get('ROS_LOG_DIR'):
    os.environ['ROS_LOG_DIR'] = tempfile.mkdtemp(prefix='sonar-outage-evidence-')
scratch = tempfile.TemporaryDirectory(prefix='sonar-outage-')
factory = SimpleNamespace(mktemp=lambda name: Path(
    tempfile.mkdtemp(prefix=name, dir=scratch.name)))
fixture = None
evidence = {'physical_acceptance': False, 'passed': False, 'params': str(module.PARAMS_FILE),
            'log_dir': os.environ['ROS_LOG_DIR']}
started = time.monotonic()
def timed_out(_signal, _frame):
    raise TimeoutError('30-second isolated case budget exhausted')
signal.signal(signal.SIGALRM, timed_out)
signal.alarm(30)
try:
    fixture = module.monitor.__wrapped__(factory)
    monitor = next(fixture)
    bridge = SimpleNamespace(
        get_clock=monitor.get_clock, get_logger=monitor.get_logger,
        sonar_pub=monitor.sonar_pub, _state_lock=threading.Lock(),
        _lidar=LidarState(), _lidar_cutoff=0.,
        _publish_with_timing=lambda publisher, message, topic: publisher.publish(message),
    )
    bridge._record_lidar_section = lambda data, received_at: PatrolBotBridge._record_lidar_section(
        bridge, data, received_at)
    bridge._publish_sonar = lambda data, stamp: PatrolBotBridge._publish_sonar(bridge, data, stamp)
    rear_acquired = None
    aux_frames = []
    def sonar(_obstacle=False):
        now = time.monotonic()
        age = 0 if rear_acquired is None else int((now - rear_acquired) * 1000)
        # AUX continues even after the SBC would omit SONAR. The bridge must
        # also defend against a sender retaining points with an expired age.
        PatrolBotBridge._parse_aux(
            bridge, f'AUX:SONAR=|SONAR_AGE_MS={age}', received_at=now)
        aux_frames.append(age)
    monitor.sonar = sonar
    module.assert_velocity(monitor.command(-.05), -.05)
    samples = []
    sub = monitor.create_subscription(Twist, '/input/navi',
        lambda msg: samples.append((time.monotonic(), msg.linear.x, msg.angular.z)), 10)
    assert module.wait_until(lambda: sub.get_publisher_count() == 1)
    # Keep scan, AUX and commands alive while rear acquisition freezes.
    last_sonar = time.monotonic()
    rear_acquired = last_sonar
    command = Twist(); command.linear.x = -.05
    while time.monotonic() - last_sonar < .60:
        monitor.scan()
        monitor.command_pub.publish(command)
        time.sleep(.01)
    moving = [t for t, linear, angular in samples if linear < -.001]
    zeros = [t for t, linear, angular in samples if linear == 0. and angular == 0.]
    assert moving, 'no nonzero flow during fresh-sonar portion'
    assert zeros, 'no zero output by .60s sonar-loss deadline'
    onset = zeros[0] - last_sonar
    assert .5 <= onset <= .60, ('sonar-loss hold outside existing budget', onset)
    assert all(linear == 0. and angular == 0. for t, linear, angular in samples if t >= zeros[0]), 'hold released while sonar stayed stale'
    assert any(age > 500 for age in aux_frames), 'AUX did not continue through stale rear acquisition'
    rear_acquired = None
    module.assert_velocity(monitor.command(-.05), -.05)
    evidence.update(passed=True, zero_hold_onset_s=onset, recovery_without_restart=True,
                    fresh_nonzero_samples=len(moving), stale_zero_samples=len(zeros),
                    continued_aux_frames=len(aux_frames))
except Exception as error:
    evidence['failure'] = str(error)
    raise
finally:
    try:
        if fixture is not None:
            fixture.close()
    except BaseException as error:
        evidence.update(passed=False, cleanup_failure=str(error))
        raise
    finally:
        try:
            scratch.cleanup()
        finally:
            signal.alarm(0)
            evidence['elapsed_s'] = time.monotonic() - started
            print(json.dumps({'event': 'sonar_outage_evidence', **evidence}), flush=True)
            assert evidence['elapsed_s'] <= 30., '30-second isolated case budget exhausted'
