"""Exercise a test-only, generation-isolated handoff on the real ROS command chain."""
from contextlib import ExitStack
from concurrent.futures import ThreadPoolExecutor
import json
import os
from pathlib import Path
import subprocess
import sys
import threading
import time
from uuid import UUID, uuid4

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'ros2_ws/src/patrolbot_bridge/test'))
sys.path.insert(0, str(ROOT / 'ros2_ws/src/patrolbot_navigation/test'))
from test_fake_sbc_integration import build_harness, wait_until
from test_collision_monitor_integration import CollisionHarness
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TransformStamped, Twist
from lifecycle_msgs.srv import ChangeState, GetState
from nav2_msgs.action import FollowPath
from patrolbot_bridge.drive_generations import ManualOwner, NavigationOwner
from rclpy.action import ActionClient, ActionServer
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2
from std_msgs.msg import Bool
from tf2_ros import StaticTransformBroadcaster
from unique_identifier_msgs.msg import UUID as GoalUUID


def stop(process):
    assert process.poll() is None, process.returncode
    process.terminate()
    try:
        assert process.wait(timeout=5.) in (0, -15)
    except subprocess.TimeoutExpired:
        process.kill()
        process.wait(timeout=5.)
        pytest.fail(f'ROS child needed a forced kill: {process.args[0]}')


def lifecycle_driver(client, path):
    # Keep these handles until the executor stops. Destroying them while
    # the executor is rebuilding its wait set can race that wait set.
    group = MutuallyExclusiveCallbackGroup()
    service = client.create_client(ChangeState, path + '/change_state', callback_group=group)
    state = client.create_client(GetState, path + '/get_state', callback_group=group)
    assert service.wait_for_service(timeout_sec=8.) and state.wait_for_service(timeout_sec=8.), path

    def read_state():
        for _ in range(5):
            observed = state.call_async(GetState.Request())
            if wait_until(observed.done, timeout=1.):
                return observed.result().current_state.id
            observed.cancel()
        pytest.fail(f'{path}: no lifecycle state response')

    def transition(change):
        prior, expected = {1: (1, 2), 3: (2, 3), 4: (3, 2), 2: (2, 1)}[change]
        assert read_state() == prior, (path, change, prior)
        for _ in range(2):
            request = ChangeState.Request()
            request.transition.id = change
            future = service.call_async(request)
            replied = wait_until(future.done, timeout=2.)
            if replied:
                assert future.result().success, (path, change)
            else:
                future.cancel()
            observed = read_state()
            if observed == expected:
                return
            # Confirm the original state again before retrying a mutation
            # whose reply was lost. An unknown/intermediate state fails.
            assert not replied and observed == prior and read_state() == prior, (
                path, change, observed, expected)
        pytest.fail(f'{path} did not confirm lifecycle state {expected}')

    return transition


def start_graph(stack, client, graph, output):
    """Rebuild all stateful command stages with distinct velocity topics."""
    nav_path = ROOT / 'ros2_ws/src/patrolbot_navigation/config/nav2_params.yaml'
    defaults = ROOT / 'ros2_ws/src/patrolbot-launch/param/defaults'
    nav = yaml.safe_load(nav_path.read_text())
    nodes = [
        ('twist_mux', 'twist_mux', 'nav_command_mux', nav, ('cmd_vel_out:=cmd_vel_nav',), False),
        ('nav2_velocity_smoother', 'velocity_smoother', 'velocity_smoother', nav,
         ('cmd_vel:=cmd_vel_nav',), True),
        ('nav2_collision_monitor', 'collision_monitor', 'collision_monitor', nav,
         ('scan:=/scan', 'sonar:=/sonar'), True),
        ('twist_mux', 'twist_mux', 'cmd_vel_mux', yaml.safe_load((defaults / 'mux.yaml').read_text()),
         (), False),
        ('nav2_velocity_smoother', 'velocity_smoother', 'teleop_velocity_smoother',
         yaml.safe_load((defaults / 'smoother.yaml').read_text()),
         ('cmd_vel:=cmd_vel_out', 'cmd_vel_smoothed:=cmd_vel'), True),
    ]
    params = output / f'{graph}-params.yaml'
    params.write_text(yaml.safe_dump({f'/{graph}/{name}': config[name]
                                      for _, _, name, config, _, _ in nodes}))
    for package, exe, name, _, remaps, lifecycle in nodes:
        with (output / f'{graph}-{name}.log').open('w') as log:
            args = [str(Path(get_package_prefix(package)) / 'lib' / package / exe),
                    '--ros-args', '-r', f'__ns:=/{graph}', '-r', f'__node:={name}',
                    '--params-file', str(params)]
            for remap in remaps:
                args += ['-r', remap]
            process = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT)
        stack.callback(stop, process)
        if lifecycle:
            transition = lifecycle_driver(client, f'/{graph}/{name}')
            transition(1)
            stack.callback(transition, 2)
            transition(3)
            stack.callback(transition, 4)


def velocity(line):
    return tuple(map(float, line.split(':')[1:]))


@pytest.fixture
def isolated_handoff(tmp_path, monkeypatch):
    assert os.environ.get('PATROLBOT_ISOLATED_TEST') == '1'
    assert os.environ.get('PATROLBOT_RUN_INTEGRATION') == '1'
    assert int(os.environ['ROS_DOMAIN_ID']) >= 90
    assert {path.name for path in Path('/sys/class/net').iterdir()} == {'lo'}
    monkeypatch.setenv('PATROLBOT_STATE_DIR', str(tmp_path))
    # Keep the production TCP timeout while both real graphs activate. The
    # replacement tests explicitly drop the socket instead of waiting for it.
    authority = object()
    with build_harness(receive_timeout=3.0, test_drive_authority=authority) as resources:
        yield (*resources, authority)


@pytest.mark.parametrize('fresh_forward', [False, True], ids=['turn', 'lower-forward'])
def test_old_graph_cannot_inherit_a_fresh_owner(isolated_handoff, fresh_forward):
    output = Path(os.environ['HANDOFF_EVIDENCE_DIR'])
    if fresh_forward:
        output /= 'lower-forward'
        output.mkdir()
    trace = {'passed': False, 'retained_callback': {}, 'stages': {}}
    held = threading.Event()
    release = threading.Event()
    handled = threading.Event()

    with ExitStack() as fixture:
        fake, bridge, client, _executor, authority = isolated_handoff
        fixture.callback(release.set)
        handoff = bridge._drive_generations
        parent = handoff.open_parent(authority, 'navigate_to_pose', uuid4())
        owner = handoff.reserve_child(authority, parent, uuid4())
        old = handoff.begin(authority, owner, 'old', parent=parent, accepted_child=owner.child)
        assert old is not None
        manual = ManualOwner('physical')
        session = bridge._session_generation
        publishers = {
            'producer': client.create_publisher(Twist, '/old/input/nav_controller', 10),
            'manual': client.create_publisher(Twist, '/fresh/input/joy', 10),
            'safety': client.create_publisher(Twist, '/fresh/input/safety_controller', 10),
        }
        deadman = client.create_publisher(Bool, '/patrolbot/manual_active', 10)
        client.scan_pub = client.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        client.sonar_pub = client.create_publisher(PointCloud2, '/sonar', qos_profile_sensor_data)
        broadcaster = StaticTransformBroadcaster(client)
        tf = TransformStamped()
        tf.header.stamp = client.get_clock().now().to_msg()
        tf.header.frame_id = 'base_link'
        tf.child_frame_id = 'laser_frame'
        tf.transform.rotation.w = 1.
        broadcaster.sendTransform(tf)

        def wire():
            with fake._lock:
                return [(session, line) for session, line in fake.received if line.startswith('DRIVE:')]

        samples = trace['stages']
        observation_groups = []
        for topic in ('/old/cmd_vel_nav', '/old/cmd_vel_smoothed', '/old/input/navi',
                      '/old/cmd_vel', '/fresh/cmd_vel_out', '/fresh/cmd_vel'):
            samples[topic] = []

            def observe(msg, _info, topic=topic):
                samples[topic].append([time.monotonic(), msg.linear.x, msg.angular.z])

            group = MutuallyExclusiveCallbackGroup()
            observation_groups.append(group)
            client.create_subscription(Twist, topic, observe, 10, callback_group=group)

        capture = threading.Event()
        capture_lock = threading.Lock()

        def old_callback(msg, info, binding):
            with capture_lock:
                retained = capture.is_set() and msg.linear.x > .01 and not held.is_set()
                if retained:
                    trace['retained_callback']['taken'] = time.monotonic()
                    held.set()
            if retained:
                assert release.wait(12.), 'old callback was never released'
            accepted = bridge.cmd_vel_callback(msg, info, drive_holder=binding)
            if retained:
                trace['retained_callback'].update(accepted=accepted, returned=time.monotonic())
                handled.set()

        bridge._subscribe_test_drive(old, old_callback)
        old_command, late_command, new_command = Twist(), Twist(), Twist()
        old_command.linear.x = .12
        late_command.linear.x = .18
        if fresh_forward:
            new_command.linear.x = .08
        else:
            new_command.angular.z = -.10
        new_drive = f'DRIVE:{new_command.linear.x}:{new_command.angular.z}'
        inputs = {'producer': old_command}
        input_lock = threading.Lock()

        def switch(**values):
            with input_lock:
                inputs.clear()
                inputs.update(values)
            return time.monotonic()

        def tick():
            CollisionHarness.scan(client)
            CollisionHarness.sonar(client)
            with input_lock:
                for key, command in inputs.items():
                    publishers[key].publish(command)
                if 'manual' in inputs:
                    deadman.publish(Bool(data=True))

        timer = client.create_timer(.03, tick)
        try:
            with ExitStack() as stack:
                start_graph(stack, client, 'old', output)
                start_graph(stack, client, 'fresh', output)
                stack.callback(release.set)
                assert wait_until(lambda: all(p.get_subscription_count() for p in publishers.values()))
                assert wait_until(lambda: (1, 'DRIVE:0.12:0.0') in wire())
                for stage in ('/old/cmd_vel_nav', '/old/cmd_vel_smoothed', '/old/input/navi'):
                    assert any(x > .10 for _, x, _ in samples[stage]), stage
                capture.set()
                assert held.wait(2.)
                before = len(wire())
                assert handoff.close(object(), old, owner) is None
                assert handoff.close(
                    authority, old, NavigationOwner(owner.parent, owner.child)) is None
                receipt = handoff.retire_parent(authority, parent)
                assert receipt is not None
                assert wait_until(lambda: any(velocity(line) == (0., 0.) for _, line in wire()[before:]))
                zero = next(i for i, (_, line) in enumerate(wire()) if
                            i >= before and velocity(line) == (0., 0.))
                trace['zero_wire_index'] = zero
                assert handoff.admit(authority, None, manual, 'fresh') is None
                assert handoff.admit(authority, object(), manual, 'fresh') is None
                assert handoff.admit(authority, receipt, manual, 'old') is None
                assert handoff.admit(
                    authority, receipt, NavigationOwner(owner.parent, uuid4()), 'fresh') is None
                assert handoff.begin(authority, manual, 'fresh') is None
                bridge._epoch.require_lidar_seed()
                fresh = handoff.admit(authority, receipt, manual, 'fresh')
                assert fresh is not None and fresh is not old
                bridge._subscribe_test_drive(fresh)
                trace['fresh_admitted_at'] = time.monotonic()
                assert not bridge._manual_drive_allowed()
                # A producer frame prepared under the old holder is emitted
                # late, while the fresh graph has an admitted manual owner.
                switch(manual=new_command)
                assert wait_until(lambda: (1, new_drive) in wire()[zero:], timeout=4.)
                assert bridge._manual_drive_allowed()
                assert handoff.close(authority, old, owner) is None
                assert handoff.admit(authority, receipt, manual, 'replay') is None
                delayed_producer = switch(manual=new_command, producer=late_command)
                # This value was never sent before the handoff: old samples
                # already in DDS queues cannot satisfy the first two checks.
                assert wait_until(lambda: any(t > delayed_producer and x == .18
                                              for t, x, _ in samples['/old/cmd_vel_nav']), timeout=4.)
                for stage in ('/old/cmd_vel_smoothed', '/old/cmd_vel'):
                    assert wait_until(lambda: any(t > delayed_producer and x > .14
                                                  for t, x, _ in samples[stage]), timeout=4.), stage
                trace['late_producer_at'] = delayed_producer
                # The old input now stays silent. Its real smoother continues
                # emitting, including after the final bridge callback is released.
                tail = switch(manual=new_command)
                release.set()
                assert handled.wait(2.)
                assert wait_until(lambda: any(t > tail and x > .14
                                              for t, x, _ in samples['/old/cmd_vel']))
                before_safety = len(wire())
                safety_at = switch(manual=new_command, safety=Twist())
                final_mux = samples['/fresh/cmd_vel_out']
                assert wait_until(lambda: any(t >= safety_at and x == z == 0.
                                              for t, x, z in final_mux))
                mux_zero_at = next(t for t, x, z in final_mux if t >= safety_at and x == z == 0.)
                assert wait_until(lambda: len([row for row in samples['/fresh/cmd_vel_out']
                                               if row[0] >= mux_zero_at]) >= 5)
                assert all(x == z == 0. for t, x, z in final_mux if t >= mux_zero_at)
                assert wait_until(lambda: any(t > safety_at and x == z == 0.
                                              for t, x, z in samples['/fresh/cmd_vel']))
                assert wait_until(lambda: (1, 'DRIVE:0.0:0.0') in wire()[before_safety:])
                safety_zero = wire().index((1, 'DRIVE:0.0:0.0'), before_safety)
                marker = Twist()
                marker.linear.x = -0.
                assert bridge.cmd_vel_callback(marker, drive_holder=fresh)
                assert wait_until(lambda: (1, 'DRIVE:-0.0:0.0') in wire()[zero:])
                trace['safety_at'] = safety_at
                trace['safety_wire_index'] = safety_zero
            post = wire()[zero:]
            assert fake.connections == 1 and bridge._session_generation == session
            assert all(peer_session == 1 and 0. <= x <= new_command.linear.x + 1e-9
                       and new_command.angular.z - 1e-9 <= z <= 0.
                       for peer_session, line in post for x, z in [velocity(line)]), post
            assert trace['retained_callback']['accepted'] is False
            assert all(velocity(line) == (0., 0.) for _, line in wire()[safety_zero:])
            trace['passed'] = True
        finally:
            release.set()
            timer.cancel()
            trace['wire'] = wire()
            (output / 'trace.json').write_text(json.dumps(trace, indent=2) + '\n')


@pytest.mark.parametrize('close_first', [True, False])
def test_work_cannot_cross_socket_replacement(isolated_handoff, close_first):
    fake, bridge, _client, _executor, authority = isolated_handoff
    handoff = bridge._drive_generations
    owner = NavigationOwner(None, uuid4())
    old = handoff.begin(authority, owner, 'old')
    assert old is not None
    session = bridge._session_generation
    receipt = None
    if close_first:
        receipt = handoff.close(authority, old, owner)
        assert receipt is not None
        assert wait_until(lambda: (1, 'DRIVE:0.0:0.0') in fake.received)
    command = Twist()
    command.linear.x = .08
    pending = threading.Event()
    release = threading.Event()

    def fresh_manual_eligible():
        bridge._manual_active_cb(Bool(data=True))
        with bridge._epoch.lock:
            return bridge._manual_drive_allowed()

    def queued():
        pending.set()
        assert release.wait(5.)
        assert fresh_manual_eligible()
        return bridge.cmd_vel_callback(command, drive_holder=old)

    with ThreadPoolExecutor(max_workers=1) as executor:
        callback = executor.submit(queued)
        try:
            assert pending.wait(2.)
            fake.drop_connection()
            assert wait_until(lambda: fake.connections == 2 and bridge._link_connected
                              and bridge._session_generation != session and bridge._flags_at > 0)
            assert wait_until(fresh_manual_eligible, timeout=3.)
            manual = ManualOwner('physical')
            assert handoff.admit(authority, receipt, manual, 'fresh') is None
            assert handoff.begin(authority, manual, 'fresh') is None
        finally:
            release.set()
        accepted = callback.result(timeout=2.)
    assert handoff.close(authority, old, owner) is None
    assert bridge.cmd_vel_callback(command) is False
    # Untagged safety zero still has the ordinary writer on the new
    # connection, even though motion admission cannot be reopened.
    marker = Twist()
    marker.linear.x = -0.
    assert bridge.cmd_vel_callback(marker) is True
    assert wait_until(lambda: (2, 'DRIVE:-0.0:0.0') in fake.received)
    with fake._lock:
        replacement = [line for session, line in fake.received
                       if session == 2 and line.startswith('DRIVE:')]
    output = Path(os.environ['HANDOFF_EVIDENCE_DIR'])
    (output / f'reconnect-close-first-{close_first}.json').write_text(
        json.dumps({'accepted': accepted, 'replacement_wire': replacement}, indent=2) + '\n')
    assert accepted is False
    assert all(velocity(line) == (0., 0.) for line in replacement)


def test_retirement_waits_for_an_inflight_writer(isolated_handoff, monkeypatch):
    fake, bridge, _client, _executor, authority = isolated_handoff
    fence = bridge._drive_generations
    parent = fence.open_parent(authority, 'navigate_to_pose', uuid4())
    action = fence.reserve_child(authority, parent, uuid4())
    owner = fence.begin(authority, action, 'old', parent=parent, accepted_child=action.child)
    assert owner is not None
    safety = Twist()
    safety.angular.z = -0.
    assert bridge.cmd_vel_callback(safety) is True
    assert wait_until(lambda: (1, 'DRIVE:0.0:-0.0') in fake.received)
    allowed = fence.allows_locked
    checked = threading.Event()
    release = threading.Event()
    close_started = threading.Event()

    def wait_inside_writer(holder):
        assert bridge.sock_lock.locked()
        result = allowed(holder)
        checked.set()
        assert release.wait(2.)
        return result

    def close():
        close_started.set()
        return fence.retire_parent(authority, parent)

    monkeypatch.setattr(fence, 'allows_locked', wait_inside_writer)
    first = Twist()
    first.linear.x = .08
    marker = Twist()
    marker.linear.x = -0.
    with ThreadPoolExecutor(max_workers=2) as executor:
        pending = executor.submit(bridge.cmd_vel_callback, first, drive_holder=owner)
        try:
            assert checked.wait(2.), 'no writer reached the critical section'
            retirement = executor.submit(close)
            assert close_started.wait(2.)
            assert not retirement.done()
        finally:
            release.set()
        assert pending.result(timeout=2.) is True
        receipt = retirement.result(timeout=2.)
    assert receipt is not None
    new = fence.admit(authority, receipt, ManualOwner('web'), 'fresh')
    assert new is not None
    assert bridge.cmd_vel_callback(first, drive_holder=owner) is False
    assert bridge.cmd_vel_callback(marker, drive_holder=new) is True
    assert wait_until(lambda: (1, 'DRIVE:-0.0:0.0') in fake.received)
    drive = [line for session, line in fake.received if session == 1 and line.startswith('DRIVE:')]
    output = Path(os.environ['HANDOFF_EVIDENCE_DIR'])
    (output / 'writer-before-close.json').write_text(json.dumps(drive, indent=2) + '\n')
    assert drive[-3:] == ['DRIVE:0.08:0.0', 'DRIVE:0.0:0.0', 'DRIVE:-0.0:0.0']


def test_action_handle_cannot_borrow_manual_evidence(isolated_handoff):
    fake, bridge, client, _executor, authority = isolated_handoff
    fence = bridge._drive_generations
    child = uuid4()
    admitted = []
    finish = threading.Event()
    # Use an accepted direct action handle, not a UUID taken from a status
    # topic. The test process owns this endpoint and its admission authority.
    def execute(handle):
        owner = NavigationOwner(None, UUID(bytes=bytes(handle.goal_id.uuid)))
        binding = fence.begin(authority, owner, 'accepted')
        admitted.append((owner, binding))
        try:
            completed = finish.wait(15.)
        finally:
            fence.close(authority, binding, owner)
        if completed:
            handle.succeed()
        else:
            handle.abort()
        return FollowPath.Result()

    client.fixture_action = ActionServer(client, FollowPath, '/fixture_follow_path', execute,
                                         callback_group=ReentrantCallbackGroup())
    with ExitStack() as cleanup:
        cleanup.callback(finish.set)
        action = ActionClient(client, FollowPath, '/fixture_follow_path')
        assert action.wait_for_server(timeout_sec=5.)
        response = action.send_goal_async(
            FollowPath.Goal(), goal_uuid=GoalUUID(uuid=list(child.bytes)))
        assert wait_until(response.done)
        assert response.result().accepted
        assert wait_until(lambda: admitted)
        owner, binding = admitted[0]
        assert binding is not None and owner.child == child

        cmd = Twist()
        cmd.linear.x = .08
        assert bridge.cmd_vel_callback(cmd, drive_holder=binding) is True
        assert wait_until(lambda: (1, 'DRIVE:0.08:0.0') in fake.received)

        bridge._epoch.require_lidar_seed()
        joy = client.create_publisher(Bool, '/patrolbot/manual_active', 10)
        web = client.create_publisher(Bool, '/patrolbot/web_teleop_active', 10)

        def report(pub, field):
            before = getattr(bridge, field)
            assert wait_until(lambda: pub.get_subscription_count() > 0)
            pub.publish(Bool(data=True))
            assert wait_until(lambda: getattr(bridge, field) > before)

        report(joy, '_manual_active_at')
        with bridge._epoch.lock:
            assert bridge._manual_drive_allowed()
            assert not bridge._epoch.commands_allowed
        assert bridge.cmd_vel_callback(cmd, drive_holder=binding) is False
        assert fence.close(authority, binding, NavigationOwner(None, child)) is None
        receipt = fence.close(authority, binding, owner)
        assert receipt is not None
        assert wait_until(lambda: (1, 'DRIVE:0.0:0.0') in fake.received)

        report(web, '_web_teleop_active_at')
        fresh = fence.admit(authority, receipt, ManualOwner('web'), 'dashboard')
        assert fresh is not None
        cmd.angular.z = -.1
        assert bridge.cmd_vel_callback(cmd, drive_holder=fresh) is False
        # Simulate a callback delivered late with a source timestamp from
        # before the handoff, while the legacy receive timestamp is fresh.
        bridge._web_teleop_active_cb(Bool(data=True), {'source_timestamp': fresh.admitted_at_ns})
        assert bridge.cmd_vel_callback(cmd, drive_holder=fresh) is False
        report(joy, '_manual_active_at')
        assert bridge.cmd_vel_callback(cmd, drive_holder=fresh) is False
        assert bridge.cmd_vel_callback(Twist()) is True
        report(web, '_web_teleop_active_at')
        assert bridge.cmd_vel_callback(cmd, drive_holder=fresh) is True
        assert wait_until(lambda: (1, 'DRIVE:0.08:-0.1') in fake.received)
        web.publish(Bool(data=False))
        assert wait_until(lambda: bridge.cmd_vel_callback(cmd, drive_holder=fresh) is False)
        finish.set()
        terminal = response.result().get_result_async()
        assert wait_until(terminal.done)
        with bridge._epoch.lock, bridge.sock_lock:
            assert fence.allows_locked(fresh)
            assert not fence.allows_locked(binding)


@pytest.mark.parametrize('outer', ['navigate_to_pose', 'navigate_through_poses'])
def test_portable_parent_lifetime_at_real_writer(isolated_handoff, outer):
    """Trusted fixture adapter, not a claim of BT dispatch/server ingress wiring."""
    fake, bridge, _client, _executor, authority = isolated_handoff
    gate = bridge._drive_generations
    parent = gate.open_parent(authority, outer, uuid4())
    first = gate.reserve_child(authority, parent, uuid4())
    holder = gate.begin(authority, first, 'first', parent=parent, accepted_child=first.child)
    assert holder is not None
    old = Twist()
    old.linear.x = .12
    assert bridge.cmd_vel_callback(old, drive_holder=holder) is True
    # A terminal FollowPath closes its child; a retry/recovery can use P again.
    receipt = gate.close(authority, holder, first)
    second = gate.reserve_child(authority, parent, uuid4())
    retry = gate.admit(authority, receipt, second, 'retry',
                       parent=parent, accepted_child=second.child)
    assert retry is not None
    assert bridge.cmd_vel_callback(old, drive_holder=retry) is True
    pending = gate.reserve_child(authority, parent, uuid4())
    receipt = gate.retire_parent(authority, parent)
    assert receipt is not None
    assert wait_until(lambda: len([line for _, line in fake.received
                                   if line == 'DRIVE:0.0:0.0']) >= 2)
    with fake._lock:
        boundary = len(fake.received)
    assert gate.open_parent(authority, outer, uuid4()) is None
    replacement = gate.open_parent(authority, outer, uuid4(), receipt=receipt)
    fresh_child = gate.reserve_child(authority, replacement, uuid4())
    # A late response fails before consuming Q's zero receipt, even for another UUID.
    for accepted in (pending.child, uuid4()):
        assert gate.admit(authority, receipt, pending, 'late',
                          parent=parent, accepted_child=accepted) is None
    fresh = gate.admit(authority, receipt, fresh_child, 'fresh',
                       parent=replacement, accepted_child=fresh_child.child)
    assert fresh is not None
    assert gate.retire_parent(authority, parent) is None
    assert gate.close(authority, retry, second) is None
    assert bridge.cmd_vel_callback(old, drive_holder=holder) is False
    assert bridge.cmd_vel_callback(old, drive_holder=retry) is False
    command = Twist()
    command.linear.x = .08
    assert bridge.cmd_vel_callback(command, drive_holder=fresh) is True
    assert wait_until(lambda: (1, 'DRIVE:0.08:0.0') in fake.received[boundary:])
    assert bridge.cmd_vel_callback(Twist()) is True
    assert gate.retire_parent(authority, replacement) is not None
    assert bridge.cmd_vel_callback(command, drive_holder=fresh) is False
    marker = Twist()
    marker.angular.z = -0.
    assert bridge.cmd_vel_callback(marker) is True
    assert wait_until(lambda: (1, 'DRIVE:0.0:-0.0') in fake.received[boundary:])
    with fake._lock:
        tail = [line for _, line in fake.received[boundary:] if line.startswith('DRIVE:')]
    assert all(velocity(line) in ((0., 0.), (.08, 0.)) for line in tail), tail
    output = Path(os.environ['HANDOFF_EVIDENCE_DIR'])
    (output / f'parent-lifetime-{outer}.json').write_text(json.dumps(tail, indent=2) + '\n')
