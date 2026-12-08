"""Replay checked native RPP output through the real ROS graph and bridge."""
from contextlib import ExitStack
import json
import math
import os
from pathlib import Path
import struct
import threading
import time

from integration_generation_handoff import CollisionHarness, start_graph, velocity
from geometry_msgs.msg import TransformStamped, Twist
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2
import test_fake_sbc_integration as harness
from tf2_ros import StaticTransformBroadcaster


class WirePeer(harness.FakeSbc):
    def __init__(self, **kwargs):
        self.drive_receipts = []
        super().__init__(**kwargs)

    def _reply(self, connection, line):
        if line.startswith('DRIVE:'):
            with self._lock:
                self.drive_receipts.append([time.monotonic(), self.connections, line])
        super()._reply(connection, line)


def load_rpp_results():
    records = [json.loads(line) for line in Path('/rpp/rpp-results.jsonl').read_text().splitlines()]
    assert len(records) == 11
    for record in records:
        bits = [int.from_bytes(struct.pack('!d', value), 'big') for value in record['pair']]
        assert bits == [int(value, 16) for value in record['bits']]
        linear, angular = record['pair']
        cap_linear, cap_angular = record['caps']
        assert 0. <= linear <= cap_linear <= .26 and abs(angular) <= cap_angular <= .70
    return records


def test_bounded_rpp_pairs_through_real_ros_and_tcp(tmp_path, monkeypatch):
    assert os.environ.get('PATROLBOT_ISOLATED_TEST') == '1'
    assert os.environ.get('PATROLBOT_RUN_INTEGRATION') == '1'
    assert int(os.environ['ROS_DOMAIN_ID']) >= 90
    assert {path.name for path in Path('/sys/class/net').iterdir()} == {'lo'}
    output = Path(os.environ['SPEED_WIRE_EVIDENCE'])
    rpp = load_rpp_results()
    stages = {key: [] for key in ('cmd_vel_nav', 'cmd_vel_smoothed', 'input/navi', 'cmd_vel_out', 'cmd_vel')}
    trace = {'passed': False, 'rpp': rpp, 'stages': stages, 'phases': [], 'bridge_ingress': [],
             'source_head': (output / 'source-head.txt').read_text().strip()}
    monkeypatch.setenv('PATROLBOT_STATE_DIR', str(tmp_path))
    monkeypatch.setattr(harness, 'FakeSbc', WirePeer)

    with harness.build_harness(receive_timeout=3.0, keep_seed_publisher=True) as (
            fake, bridge, client, _executor):
        inputs = {
            'nav': client.create_publisher(Twist, '/trial/input/nav_controller', 10),
            'backup': client.create_publisher(Twist, '/trial/input/nav_behavior', 10),
        }
        client.scan_pub = client.create_publisher(LaserScan, '/fixture_scan', qos_profile_sensor_data)
        client.sonar_pub = client.create_publisher(PointCloud2, '/fixture_sonar', qos_profile_sensor_data)
        broadcaster = StaticTransformBroadcaster(client)
        tf = TransformStamped()
        tf.header.stamp = client.get_clock().now().to_msg()
        tf.header.frame_id = 'base_link'
        tf.child_frame_id = 'laser_frame'
        tf.transform.rotation.w = 1.
        broadcaster.sendTransform(tf)

        def forward(msg, info):
            seen = time.monotonic()
            source = info['source_timestamp'] if isinstance(info, dict) else info.source_timestamp
            if msg.linear.x != 0. or msg.angular.z != 0.:
                with bridge._epoch.lock:
                    trace['bridge_ingress'].append({
                        'at': seen,
                        'source_timestamp_ns': source,
                        'pair': [msg.linear.x, msg.angular.z],
                        'navigation_allowed': bridge._epoch.commands_allowed,
                        'epoch_stage': bridge._epoch.status_stage,
                        'odom_receipt_age_s': seen - bridge._pose_at,
                        'lidar_ready': bridge._lidar_ready(),
                        'connection': bridge._session_generation,
                    })
            bridge.cmd_vel_callback(msg, info)

        # Keep measurement callbacks from contending with bridge services.
        ingress_group = MutuallyExclusiveCallbackGroup()
        bridge.create_subscription(
            Twist, '/trial/cmd_vel', forward, 10, callback_group=ingress_group)
        observation_groups = []
        for key, samples in stages.items():
            def receive(msg, info, samples=samples):
                source = info['source_timestamp'] if isinstance(info, dict) else info.source_timestamp
                samples.append([time.monotonic(), source, msg.linear.x, msg.angular.z])

            group = MutuallyExclusiveCallbackGroup()
            observation_groups.append(group)
            # Trace readers must not hold up the real reliable command path.
            client.create_subscription(
                Twist, '/trial/' + key, receive, qos_profile_sensor_data, callback_group=group)
        active_lock = threading.Lock()
        active = ('nav', 0., 0., '')

        def request(pair=(0., 0.), owner='nav', obstacle=''):
            nonlocal active
            with active_lock:
                active = (owner, *pair, obstacle)
                return time.monotonic()

        def tick():
            with active_lock:
                owner, linear, angular, obstacle = active
                CollisionHarness.scan(client, obstacle=obstacle == 'front')
                CollisionHarness.sonar(client, obstacle=obstacle == 'rear')
                msg = Twist()
                msg.linear.x, msg.angular.z = linear, angular
                inputs[owner].publish(msg)

        def received(start):
            with fake._lock:
                return [velocity(line) for t, _, line in fake.drive_receipts if t >= start]

        def peers_at(pair, start):
            return sum((x, z) == pair for x, z in received(start))

        def settle(pair, start):
            # Idle zeros don't have an unlimited publication window. Check
            # that zero was received and held; require repeats for motion.
            count = 1 if pair == (0., 0.) else 4
            with fake._lock:
                prior = next((velocity(line) for t, _, line in reversed(fake.drive_receipts)
                              if t < start), None)
            already_idle = count == 1 and prior == pair
            if not already_idle:
                assert harness.wait_until(lambda: peers_at(pair, start) >= count, timeout=6.), (
                    pair, received(start))
            if count == 1:
                time.sleep(.3)
                wire = received(start)
                if not already_idle:
                    wire = wire[wire.index(pair):]
                assert all(value == pair for value in wire)

        def completed(frame, start):
            return all(any(t >= start and (x, z) == frame for t, _, x, z in stage)
                       for stage in stages.values())

        def assert_bounds(wire, caps):
            assert wire
            assert all(abs(x) <= caps[0] + 1e-9 and abs(z) <= caps[1] + 1e-9
                       for x, z in wire), (caps, wire)

        def stop_for_obstacle(owner, pair, obstacle):
            start = request(pair, owner)
            settle(pair, start)
            stopped = request(pair, owner, obstacle)
            phase = {'case': obstacle, 'at': stopped}
            trace['phases'].append(phase)
            settle((0., 0.), stopped)
            # The original producer kept demanding motion. Collision Monitor
            # must send zero before the independent final smoother reaches zero.
            assert harness.wait_until(lambda: any(t >= stopped and (x, z) == pair
                       for t, _, x, z in stages['cmd_vel_smoothed']))
            assert harness.wait_until(lambda: any(t >= stopped and x == z == 0.
                                                  for t, _, x, z in stages['input/navi']))
            stopped_wire = received(stopped)
            first_zero = stopped_wire.index((0., 0.))
            assert all(x == z == 0. for x, z in stopped_wire[first_zero:])
            phase['zero_wire_receipts'] = len(stopped_wire) - first_zero
            settle((0., 0.), request(owner=owner, obstacle=obstacle))
            settle((0., 0.), request())

        timer = client.create_timer(.03, tick)
        try:
            with ExitStack() as stack:
                start_graph(stack, client, 'trial', output, scan='/fixture_scan', sonar='/fixture_sonar')
                # Collision Monitor eventually stops emitting repeated idle
                # zeros. Establish actual motion before measuring its stops.
                first = tuple(rpp[0]['pair'])
                primed = request(first)
                settle(first, primed)
                assert harness.wait_until(lambda: completed(first, primed), timeout=6.), (
                    'ROS observers did not see the first command', {key: len(rows) for key, rows in stages.items()})
                for index, record in enumerate(rpp):
                    pair = tuple(record['pair'])
                    if pair != (0., 0.):
                        settle((0., 0.), request())
                    start = request(pair)
                    settle(pair, start)
                    assert harness.wait_until(lambda: completed(pair, start), timeout=8.), (index, pair)
                    wire = received(start)
                    if pair == (0., 0.):
                        # A zero request stops a running stream. Confirm it at
                        # every stage before the monitor suppresses idle zeros.
                        wire = wire[wire.index(pair):]
                    assert_bounds(wire, record['caps'])
                    trace['phases'].append({'case': 'rpp', 'index': index, 'at': start,
                                            'steady_wire_receipts': peers_at(pair, start)})

                settle((0., 0.), request())
                high, low = tuple(rpp[8]['pair']), tuple(rpp[1]['pair'])
                settle(high, request(high))
                lowered = request(low)
                settle(low, lowered)
                low_nav = next(row for row in stages['cmd_vel_nav']
                               if row[0] >= lowered and tuple(row[2:]) == low)
                # Correlate the final smoother's sample at the actual bridge
                # subscription. The trace-only best-effort reader may miss
                # a short-lived intermediate value that reaches the peer.
                tail = [row for row in trace['bridge_ingress']
                        if row['source_timestamp_ns'] > low_nav[1]
                        and row['at'] >= lowered and row['pair'][0] > low[0] + .001]
                assert tail, 'expected final smoother deceleration after the lower RPP request'
                tail_pairs = {tuple(row['pair']) for row in tail}
                wire_tail = [x for x, z in received(low_nav[0]) if (x, z) in tail_pairs]
                assert wire_tail, 'lower request incorrectly treated as an immediate wire cap'
                assert_bounds(received(lowered), (.26, .70))
                trace['phases'].append({'case': 'downshift', 'at': lowered, 'lowered_mux_sample': low_nav,
                                        'tail_samples': tail, 'max_wire_above_lowered_request': max(wire_tail)})
                settle(high, request(high))
                settle((0., 0.), request())
                from_zero = request(low)
                settle(low, from_zero)
                assert_bounds(received(from_zero), low)
                trace['phases'].append({'case': 'lower_request_after_zero', 'at': from_zero})
                stop_for_obstacle('nav', tuple(rpp[0]['pair']), 'front')
                stop_for_obstacle('backup', (-.05, 0.), 'rear')
            assert fake.connections == 1
            with fake._lock:
                assert all(session == 1 and math.isfinite(x) and math.isfinite(z)
                           and -.05 - 1e-9 <= x <= .26 + 1e-9 and abs(z) <= .70 + 1e-9
                           for _, session, line in fake.drive_receipts for x, z in [velocity(line)])
            trace['passed'] = True
        finally:
            timer.cancel()
            with fake._lock:
                trace['wire'] = list(fake.drive_receipts)
            (output / 'trace.json').write_text(json.dumps(trace, indent=2) + '\n')
