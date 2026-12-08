"""Exercise the real teleop callbacks without ROS or a robot connection."""

import importlib.util
import sys
from pathlib import Path
from types import ModuleType, SimpleNamespace
from uuid import UUID

import pytest


SCRIPTS = Path(__file__).resolve().parents[1] / 'scripts'
sys.path.insert(0, str(SCRIPTS))


def stamp(seconds):
    nanos = int(seconds * 1e9)
    return SimpleNamespace(sec=nanos // 10**9, nanosec=nanos % 10**9)


def joy(now, lb=False, rb=False, lt=False, rt=False, linear=0.0):
    return SimpleNamespace(
        header=SimpleNamespace(stamp=stamp(now)),
        buttons=[0, 0, 0, 0, int(lb), int(rb), 0, 0, 0, 0, 0],
        axes=[0.0, linear, -1.0 if lt else 1.0, 0.0, 0.0,
              -1.0 if rt else 1.0, 0.0, 0.0])


def state(now, lidar='READY', generation=1, **changes):
    values = dict(
        header=SimpleNamespace(stamp=stamp(now)),
        session_generation=generation, link_connected=True,
        hardware_state_valid=True, telemetry_age=0.0,
        lidar_state=lidar, lidar_power_supported=True,
        lidar_scan_age=0.0 if lidar == 'READY' else -1.0)
    values.update(changes)
    return SimpleNamespace(**values)


class Future:
    def __init__(self, on_finish=lambda future: None):
        self.callback = None
        self.on_finish = on_finish

    def add_done_callback(self, callback):
        self.callback = callback

    def finish(self, result=None, error=None):
        self.value, self.error = result, error
        self.on_finish(self)
        self.callback(self)

    def result(self):
        if self.error:
            raise self.error
        return self.value


class Client:
    def __init__(self):
        self.ready, self.calls, self.futures = True, [], []
        self.pending = set()

    def remove_pending_request(self, future):
        self.pending.discard(future)

    def service_is_ready(self):
        return self.ready

    def call_async(self, request):
        self.calls.append(request)
        future = Future(self.pending.discard)
        self.futures.append(future)
        self.pending.add(future)
        return future


@pytest.fixture
def teleop(monkeypatch):
    class Node:
        def __init__(self, name):
            self.now, self.parameters, self.clients, self.messages = 1.0, {}, {}, []
            self.subscriptions = {}

        def declare_parameter(self, name, value):
            self.parameters[name] = value

        def get_parameter(self, name):
            return SimpleNamespace(value=self.parameters[name])

        def get_clock(self):
            return SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=int(self.now * 1e9)))

        def get_logger(self):
            return SimpleNamespace(info=lambda text: None, warn=lambda text: None,
                                   error=lambda text: None)

        def create_subscription(self, message_type, topic, callback, qos):
            self.subscriptions[topic] = callback

        def create_publisher(self, *args):
            return SimpleNamespace(publish=self.messages.append)

        def create_client(self, service, name):
            client = Client()
            self.clients[name] = client
            return client

        def create_timer(self, *args):
            pass

        def create_service(self, *args):
            pass

        def add_on_set_parameters_callback(self, callback):
            self.validate_parameters = callback

        def add_post_set_parameters_callback(self, callback):
            self.commit_parameters = callback

    class Twist:
        def __init__(self):
            self.linear = SimpleNamespace(x=0.0)
            self.angular = SimpleNamespace(z=0.0)

    class Bool:
        def __init__(self, data=False):
            self.data = data

    modules = {
        'rclpy': {}, 'rclpy.node': {'Node': Node},
        'rclpy.executors': {'ExternalShutdownException': type('Shutdown', (Exception,), {})},
        'rclpy.qos': {'qos_profile_action_status_default': object()},
        'action_msgs': {}, 'action_msgs.msg': {
            'GoalStatus': SimpleNamespace(STATUS_ACCEPTED=1, STATUS_EXECUTING=2,
                                          STATUS_CANCELING=3),
            'GoalStatusArray': object},
        'action_msgs.srv': {'CancelGoal': SimpleNamespace(Request=SimpleNamespace)},
        'geometry_msgs': {}, 'geometry_msgs.msg': {'Twist': Twist},
        'sensor_msgs': {}, 'sensor_msgs.msg': {'Joy': object},
        'std_msgs': {}, 'std_msgs.msg': {'Bool': Bool},
        'std_srvs': {}, 'std_srvs.srv': {'Trigger': SimpleNamespace(Request=SimpleNamespace)},
        'rcl_interfaces': {}, 'rcl_interfaces.msg': {'SetParametersResult': SimpleNamespace},
        'patrolbot_interfaces': {}, 'patrolbot_interfaces.msg': {'BaseState': object},
        'patrolbot_interfaces.srv': {'SetLidarPower': SimpleNamespace(Request=SimpleNamespace)},
    }
    for name, attributes in modules.items():
        module = ModuleType(name)
        module.__dict__.update(attributes)
        monkeypatch.setitem(sys.modules, name, module)
    spec = importlib.util.spec_from_file_location('teleop_under_test', SCRIPTS / 'patrolbot_joy_teleop.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    node = module.JoyTeleop()
    node.now += .01
    node.joy_cb(joy(node.now))
    node.now += .01
    return node


def chord(teleop):
    teleop.joy_cb(joy(teleop.now))
    teleop.joy_cb(joy(teleop.now, True, True, True, True, linear=1.0))


def cancel_done(teleop):
    for client in teleop.nav_cancels.values():
        client.futures[-1].finish(SimpleNamespace(return_code=0, goals_canceling=[]))


def power_client(teleop):
    return teleop.clients['/patrolbot/set_lidar_power']


def manual_joy(teleop, *, start=False, rb=False, linear=0., stamp_at=None):
    message = joy(teleop.now if stamp_at is None else stamp_at, rb=rb, linear=linear)
    message.buttons.extend([0] * (11 - len(message.buttons)))
    message.buttons[7] = int(start)
    return message


def test_start_suppresses_drive_and_requires_release_then_new_rb(teleop):
    teleop.joy_cb(manual_joy(teleop, start=True))
    teleop.tick()
    assert not teleop.active and teleop.lin_cmd == 0.
    teleop.joy_cb(manual_joy(teleop, rb=True, linear=1.))
    assert not teleop.active
    teleop.joy_cb(manual_joy(teleop))
    teleop.joy_cb(manual_joy(teleop, rb=True, linear=1.))
    teleop.tick()
    assert teleop.active and teleop.lin_cmd > 0.


def test_manual_operation_blocks_drive_and_old_released_input_cannot_rearm(teleop):
    teleop._manual_undock_cb(SimpleNamespace(data=True))
    teleop.joy_cb(manual_joy(teleop, rb=True, linear=1.))
    teleop.tick()
    assert not teleop.active and teleop.lin_cmd == 0.
    old = teleop.now
    teleop.now += .1
    teleop._manual_undock_cb(SimpleNamespace(data=False))
    teleop.joy_cb(manual_joy(teleop, stamp_at=old))
    teleop.now += .05
    teleop.joy_cb(manual_joy(teleop, rb=True, linear=1.))
    assert not teleop.active
    teleop.joy_cb(manual_joy(teleop))
    teleop.now += .05
    teleop.joy_cb(manual_joy(teleop, rb=True, linear=1.))
    teleop.tick()
    assert teleop.active and teleop.lin_cmd > 0.


def test_clearing_fault_does_not_replay_a_held_rb_or_stick(teleop):
    teleop._base_state_cb(state(teleop.now, dock_state='FAULT_STOPPED'))
    teleop.joy_cb(manual_joy(teleop, rb=True, linear=1.))
    teleop._base_state_cb(state(teleop.now, dock_state='CLEAR_CONFIRMED'))
    teleop.joy_cb(manual_joy(teleop, rb=True, linear=1.))
    teleop.tick()
    assert not teleop.active and teleop.lin_cmd == 0.
    teleop.joy_cb(manual_joy(teleop))
    teleop.joy_cb(manual_joy(teleop, rb=True, linear=1.))
    teleop.tick()
    assert teleop.active and teleop.lin_cmd > 0.


def test_tuning_hold_requires_release_then_a_new_deadman_press(teleop):
    teleop._tuning_hold_cb(SimpleNamespace(data=True))
    teleop.joy_cb(joy(teleop.now, rb=True, linear=1.))
    teleop.tick()
    assert not teleop.active
    assert teleop.lin_cmd == 0
    assert not teleop._tuning_idle(None, SimpleNamespace()).success
    teleop._tuning_hold_cb(SimpleNamespace(data=False))
    teleop.joy_cb(joy(teleop.now, rb=True, linear=1.))
    teleop.tick()
    assert not teleop.active
    assert teleop.lin_cmd == 0
    teleop.joy_cb(joy(teleop.now, rb=False))
    teleop.joy_cb(joy(teleop.now, rb=True, linear=1.))
    teleop.tick()
    assert teleop.active
    assert 0 < teleop.lin_cmd < teleop.max_lin


def test_tuning_enabled_restart_does_not_replay_an_already_held_controller(teleop, monkeypatch):
    monkeypatch.setenv('PATROLBOT_TUNING_ENABLED', '1')
    restarted = type(teleop)()
    restarted.joy_cb(joy(restarted.now, rb=True, linear=1.))
    restarted.tick()
    assert not restarted.active and restarted.lin_cmd == 0
    restarted.joy_cb(joy(restarted.now, rb=False))
    restarted.now += .02
    restarted.joy_cb(joy(restarted.now, rb=False))
    restarted.now += .02
    restarted.joy_cb(joy(restarted.now, rb=True, linear=1.))
    restarted.tick()
    assert restarted.active and restarted.lin_cmd > 0


def test_standalone_restart_requires_fresh_neutral_and_new_press(teleop):
    restarted = type(teleop)()
    restarted.now += .02
    restarted.joy_cb(joy(restarted.now, rb=True, linear=1.))
    assert not restarted.active and all(not client.calls for client in restarted.nav_cancels.values())
    restarted.joy_cb(joy(restarted.now))
    restarted.joy_cb(joy(restarted.now, rb=True, linear=1.))  # timestamp did not advance
    assert not restarted.active and all(not client.calls for client in restarted.nav_cancels.values())
    restarted.now += .02
    restarted.joy_cb(joy(restarted.now))
    restarted.now += .02
    restarted.joy_cb(joy(restarted.now, rb=True, linear=1.))
    restarted.tick()
    assert restarted.active and 0 < restarted.lin_cmd < .30


def test_tuning_policy_updates_cached_caps_only_under_acknowledged_idle_hold(teleop):
    updates = [SimpleNamespace(name=name, value=value) for name, value in {
        'max_linear': .15, 'max_linear_cap': .15, 'min_linear': .05,
        'max_angular': .35, 'max_angular_cap': .35, 'min_angular': .1,
    }.items()]
    assert not teleop.validate_parameters(updates).successful
    teleop._tuning_hold_cb(SimpleNamespace(data=True))
    assert teleop._tuning_idle(None, SimpleNamespace()).success
    assert teleop.validate_parameters(updates).successful
    for parameter in updates:
        teleop.parameters[parameter.name] = parameter.value
    teleop.commit_parameters(updates)
    assert teleop.lin_cap == .15 and teleop.ang_cap == .35
    assert teleop.max_lin <= .15 and teleop.max_ang <= .35
    assert not teleop.active and teleop.lin_cmd == teleop.ang_cmd == 0
    updates[0].value = .31
    assert not teleop.validate_parameters(updates).successful


def test_lower_then_raise_updates_real_cached_targets_but_never_rearms(teleop):
    teleop._tuning_hold_cb(SimpleNamespace(data=True))
    for linear, angular in ((.15, .35), (.30, .70)):
        updates = [SimpleNamespace(name=name, value=value) for name, value in {
            'max_linear': linear, 'max_linear_cap': linear, 'min_linear': .05,
            'max_angular': angular, 'max_angular_cap': angular, 'min_angular': .1,
        }.items()]
        assert teleop.validate_parameters(updates).successful
        for parameter in updates:
            teleop.parameters[parameter.name] = parameter.value
        teleop.commit_parameters(updates)
        assert teleop.max_lin == linear and teleop.max_ang == angular
        assert teleop.lin_cmd == teleop.ang_cmd == 0
        assert not teleop.active


def test_administrator_cap_raise_preserves_explicit_lower_operator_trim(teleop):
    message = joy(teleop.now)
    message.buttons[0] = 1  # A: lower the temporary linear trim.
    teleop.joy_cb(message)
    assert teleop.max_lin == .25 and teleop._operator_linear_trim
    teleop._tuning_hold_cb(SimpleNamespace(data=True))
    for linear in (.20, .30):
        updates = [SimpleNamespace(name=name, value=value) for name, value in {
            'max_linear': linear, 'max_linear_cap': linear, 'min_linear': .05,
        }.items()]
        assert teleop.validate_parameters(updates).successful
        for parameter in updates:
            teleop.parameters[parameter.name] = parameter.value
        teleop.commit_parameters(updates)
    assert teleop.lin_cap == .30
    assert teleop.max_lin == .20
    assert not teleop.active and teleop.lin_cmd == 0


@pytest.mark.parametrize('current,target', [('READY', False), ('OFF', True)])
def test_complete_chord_waits_for_cancel_then_sends_one_explicit_target(teleop, current, target):
    teleop._base_state_cb(state(teleop.now, current))
    chord(teleop)
    assert not power_client(teleop).calls
    cancel_done(teleop)
    assert len(power_client(teleop).calls) == 1
    request = power_client(teleop).calls[0]
    assert request.enabled is target
    assert str(UUID(request.request_id)) == request.request_id
    teleop.joy_cb(joy(teleop.now, True, True, True, True))
    teleop.tick()
    assert len(power_client(teleop).calls) == 1


def test_chord_clears_existing_ramp_and_blocks_drive_until_every_control_releases(teleop):
    teleop._base_state_cb(state(teleop.now))
    teleop.joy_cb(joy(teleop.now))
    teleop.joy_cb(joy(teleop.now, rb=True, linear=1.0))
    teleop.tick()
    assert teleop.messages[-1].linear.x > 0.0
    teleop.joy_cb(joy(teleop.now, lb=True, rb=True, linear=1.0))
    teleop.tick()
    assert teleop.messages[-1].linear.x == 0.0
    teleop.joy_cb(joy(teleop.now, rb=True, linear=1.0))
    teleop.tick()
    assert teleop.messages[-1].linear.x == 0.0
    teleop.joy_cb(joy(teleop.now))
    teleop.joy_cb(joy(teleop.now, rb=True, linear=1.0))
    teleop.tick()
    assert teleop.messages[-1].linear.x > 0.0


@pytest.mark.parametrize('abandon', ['release', 'timeout', 'stale', 'malformed', 'generation', 'disconnect'])
def test_delayed_cancel_cannot_toggle_an_abandoned_chord(teleop, abandon):
    teleop._base_state_cb(state(teleop.now))
    chord(teleop)
    if abandon == 'release':
        teleop.joy_cb(joy(teleop.now))
    elif abandon == 'timeout':
        teleop.now += 0.5
    elif abandon == 'stale':
        teleop.joy_cb(joy(0.0, True, True, True, True))
    elif abandon == 'malformed':
        message = joy(teleop.now, True, True, True, True)
        message.axes[2] = float('nan')
        teleop.joy_cb(message)
    elif abandon == 'generation':
        teleop._base_state_cb(state(teleop.now, generation=2))
    else:
        teleop._base_state_cb(state(teleop.now, link_connected=False))
    cancel_done(teleop)
    teleop.tick()
    assert not power_client(teleop).calls


@pytest.mark.parametrize('changes', [
    {'lidar_state': 'UNKNOWN'}, {'lidar_state': 'STARTING'}, {'lidar_state': 'FAULT'},
    {'lidar_power_supported': False}, {'telemetry_age': 1.0},
    {'lidar_scan_age': 1.0}, {'lidar_scan_age': float('nan')},
    {'hardware_state_valid': False}, {'link_connected': False},
])
def test_toggle_requires_fresh_known_commissioned_state(teleop, changes):
    teleop._base_state_cb(state(teleop.now, **changes))
    chord(teleop)
    if changes.get('link_connected') is False:
        assert all(not client.calls for client in teleop.nav_cancels.values())
    else:
        cancel_done(teleop)
    assert not power_client(teleop).calls


def test_toggle_refuses_missing_or_aged_base_state(teleop):
    chord(teleop)
    cancel_done(teleop)
    assert not power_client(teleop).calls
    teleop._base_state_cb(state(teleop.now))
    teleop.now += 0.6
    chord(teleop)
    cancel_done(teleop)
    assert not power_client(teleop).calls


@pytest.mark.parametrize('failure', ['exception', 'refused', 'unavailable'])
def test_no_blind_retry_after_service_failure_or_unavailability(teleop, failure):
    teleop._base_state_cb(state(teleop.now))
    client = power_client(teleop)
    if failure == 'unavailable':
        client.ready = False
    chord(teleop)
    cancel_done(teleop)
    if failure == 'exception':
        client.futures[-1].finish(error=RuntimeError('lost result'))
    elif failure == 'refused':
        client.futures[-1].finish(SimpleNamespace(accepted=False, success=False, message='busy'))
    client.ready = True
    for _ in range(3):
        teleop.tick()
        teleop.joy_cb(joy(teleop.now, True, True, True, True))
    assert len(client.calls) == (0 if failure == 'unavailable' else 1)


def test_busy_service_requires_another_complete_chord_after_result(teleop):
    teleop._base_state_cb(state(teleop.now))
    client = power_client(teleop)
    chord(teleop)
    cancel_done(teleop)
    chord(teleop)
    cancel_done(teleop)
    assert len(client.calls) == 1
    client.futures[0].finish(SimpleNamespace(accepted=True, success=True, message='sent'))
    teleop.tick()
    assert len(client.calls) == 1
    chord(teleop)
    cancel_done(teleop)
    assert len(client.calls) == 2


def test_reconnect_or_joy_timeout_cannot_rearm_a_held_chord(teleop):
    teleop._base_state_cb(state(teleop.now))
    teleop.joy_cb(joy(teleop.now))
    teleop.now += 0.5
    teleop.tick()
    teleop.joy_cb(joy(teleop.now, True, True, True, True))
    assert all(not client.calls for client in teleop.nav_cancels.values())
    assert not power_client(teleop).calls
    teleop._base_state_cb(state(teleop.now, generation=2))
    teleop.joy_cb(joy(teleop.now, True, True, True, True))
    teleop.tick()
    assert not power_client(teleop).calls


@pytest.mark.parametrize('timer_detects_gap', [False, True])
def test_receiver_gap_resets_trim_and_requires_a_fresh_neutral_frame(teleop, timer_detects_gap):
    message = joy(teleop.now, rb=True, linear=1.0)
    message.buttons[0] = 1
    teleop.joy_cb(message)
    teleop.tick()
    assert teleop.active and teleop.max_lin == .25 and teleop.lin_cmd > 0.
    cancel_done(teleop)
    before = teleop.now
    teleop.now += .55
    if timer_detects_gap:
        teleop.tick()
    teleop.joy_cb(joy(teleop.now, rb=True, linear=1.0))
    teleop.joy_cb(joy(before))  # a queued pre-gap release
    teleop.joy_cb(joy(teleop.now, rb=True, linear=1.0))
    teleop.tick()
    assert not teleop.active and teleop.lin_tgt == 0.
    assert teleop.max_lin == .30 and not teleop._operator_linear_trim
    assert all(len(client.calls) == 1 for client in teleop.nav_cancels.values())

    teleop.now += .1
    teleop.joy_cb(joy(teleop.now))
    assert not teleop.active
    teleop.now += .1
    teleop.joy_cb(joy(teleop.now, rb=True, linear=1.0))
    teleop.tick()
    assert teleop.active and 0. < teleop.lin_cmd < .30
    assert all(len(client.calls) == 2 for client in teleop.nav_cancels.values())


@pytest.mark.parametrize('blocked', [
    {'link_connected': False}, {'estop_pressed': True}, {'fault_flags': 1},
])
def test_hardware_recovery_does_not_admit_input_until_new_neutral_and_rb(teleop, blocked):
    teleop._base_state_cb(state(teleop.now))
    message = joy(teleop.now, rb=True, linear=1.0)
    message.buttons[0] = 1
    teleop.joy_cb(message)
    teleop.tick()
    assert teleop.max_lin == .25 and teleop.lin_cmd > 0.
    teleop.now += .1
    teleop._base_state_cb(state(teleop.now, **blocked))
    teleop.joy_cb(joy(teleop.now))  # release while hardware is still blocked
    assert not teleop.active and teleop.lin_cmd == 0.
    teleop.now += .1
    generation = 2 if blocked.get('link_connected') is False else 1
    teleop._base_state_cb(state(teleop.now, generation=generation))
    teleop.joy_cb(joy(teleop.now - .05))  # delayed release from before recovery
    teleop.joy_cb(joy(teleop.now, rb=True, linear=1.0))
    teleop.tick()
    assert not teleop.active and teleop.lin_cmd == 0.
    assert teleop.max_lin == (.30 if generation == 2 else .25)
    teleop.now += .1
    teleop.joy_cb(joy(teleop.now))
    teleop.now += .1
    teleop.joy_cb(joy(teleop.now, rb=True, linear=1.0))
    teleop.tick()
    assert teleop.active and teleop.lin_cmd > 0.


def test_live_controller_trim_changes_targets_but_not_deadman_or_angular_axis(teleop):
    idle = joy(teleop.now)
    idle.buttons[0] = 1
    teleop.joy_cb(idle)
    teleop.tick()
    assert teleop.max_lin == .25 and not teleop.active
    assert all(not client.calls for client in teleop.nav_cancels.values())
    teleop.joy_cb(joy(teleop.now, rb=True, linear=1.0))
    for _ in range(30):
        teleop.tick()
    assert teleop.lin_cmd == .25 and teleop.ang_cmd == 0.
    trimmed = joy(teleop.now, rb=True, linear=1.0)
    trimmed.buttons[0] = 1
    teleop.joy_cb(trimmed)
    teleop.tick()
    assert teleop.active and teleop.max_lin == .20
    assert .20 < teleop.lin_cmd < .25 and teleop.ang_cmd == 0.
    teleop.joy_cb(trimmed)
    assert teleop.max_lin == .20  # autorepeat is not a new press
    assert all(len(client.calls) == 1 for client in teleop.nav_cancels.values())


def test_controller_trim_rounding_cannot_exceed_a_fractional_cap_or_floor(teleop):
    teleop.lin_cap, teleop.max_lin = .297, .285
    teleop.ang_cap, teleop.max_ang = .694, .66
    up = joy(teleop.now, rb=True, linear=1.)
    up.buttons[3] = up.buttons[1] = 1
    up.axes[0] = 1.
    teleop.joy_cb(up)
    assert teleop.lin_tgt == .297 and teleop.ang_tgt == .694

    teleop.min_lin, teleop.min_ang = .054, .104
    teleop.max_lin, teleop.max_ang = .076, .16
    down = joy(teleop.now, rb=True, linear=1.)
    down.buttons[0] = down.buttons[2] = 1
    down.axes[0] = 1.
    teleop.joy_cb(down)
    assert teleop.lin_tgt == .054 and teleop.ang_tgt == .104


def test_existing_rb_takeover_retries_cancel_and_holds_zero_after_release(teleop):
    teleop.nav_cancels['navigate_to_pose'].ready = False
    teleop.joy_cb(joy(teleop.now, rb=True, linear=1.0))
    teleop.tick()
    assert teleop.messages[-1].linear.x > 0.0
    teleop.joy_cb(joy(teleop.now))
    for _ in range(20):
        teleop.tick()
    assert teleop.messages[-1].linear.x == 0.0
    assert teleop._takeover_pending
    teleop.nav_cancels['navigate_to_pose'].ready = True
    teleop.now += 0.3
    teleop.tick()
    cancel_done(teleop)
    assert not teleop._takeover_pending


def test_manual_evidence_is_not_kept_alive_by_the_takeover_zero_hold(teleop):
    # An unconfirmable takeover latches _takeover_pending, which keeps
    # publishing priority-8 zero. That fail-closed zero hold is not manual
    # intent and must not keep the bridge's manual bypass open.
    teleop.nav_cancels['navigate_to_pose'].ready = False
    teleop.joy_cb(joy(teleop.now, rb=True, linear=1.0))
    teleop.tick()
    evidence = [m for m in teleop.messages if hasattr(m, 'data')]
    assert evidence and evidence[-1].data is True
    teleop.joy_cb(joy(teleop.now))
    for _ in range(30):
        teleop.tick()
    assert teleop._takeover_pending
    evidence = [m for m in teleop.messages if hasattr(m, 'data')]
    assert evidence[-1].data is False
    twists = [m for m in teleop.messages if hasattr(m, 'linear')]
    assert twists[-1].linear.x == 0.0


def test_gap_without_timer_cannot_preserve_an_old_pending_chord(teleop):
    teleop._base_state_cb(state(teleop.now))
    chord(teleop)
    teleop.now += 0.45
    teleop.joy_cb(joy(teleop.now, True, True, True, True))
    cancel_done(teleop)
    assert not power_client(teleop).calls


def test_input_acquisition_age_is_rechecked_in_delayed_cancel_callback(teleop):
    teleop._base_state_cb(state(teleop.now))
    teleop.now += .38
    teleop.joy_cb(joy(teleop.now - 0.36))
    teleop.joy_cb(joy(teleop.now - 0.35, True, True, True, True))
    teleop.now += 0.1
    cancel_done(teleop)
    assert not power_client(teleop).calls


def test_old_cancel_callback_requires_a_new_cancel_for_a_new_chord(teleop):
    teleop._base_state_cb(state(teleop.now))
    chord(teleop)
    old_cancel = teleop.nav_cancels['navigate_to_pose'].futures[-1]
    chord(teleop)
    old_cancel.finish(SimpleNamespace(return_code=0))
    assert not power_client(teleop).calls
    assert len(teleop.nav_cancels['navigate_to_pose'].calls) == 2
    cancel_done(teleop)
    assert len(power_client(teleop).calls) == 1


def test_base_session_change_clears_cached_drive_intent(teleop):
    teleop._base_state_cb(state(teleop.now))
    teleop.joy_cb(joy(teleop.now, rb=True, linear=1.0))
    teleop.tick()
    assert teleop.messages[-1].linear.x > 0.0
    teleop._base_state_cb(state(teleop.now, generation=2))
    teleop.tick()
    assert teleop.messages[-1].linear.x == 0.0
    assert teleop.lin_tgt == 0.0


def test_base_state_stamp_and_acquisition_age_both_gate_toggle(teleop):
    teleop._base_state_cb(state(teleop.now - 0.6))
    chord(teleop)
    cancel_done(teleop)
    assert not power_client(teleop).calls
    teleop._base_state_cb(state(teleop.now, telemetry_age=0.45))
    chord(teleop)
    teleop.now += 0.1
    cancel_done(teleop)
    assert not power_client(teleop).calls


@pytest.mark.parametrize('abandon', ['timeout', 'malformed', 'generation'])
def test_abandoned_chord_cannot_restore_rb_drive_before_full_release(teleop, abandon):
    teleop._base_state_cb(state(teleop.now))
    chord(teleop)
    if abandon == 'timeout':
        teleop.now += 0.5
        teleop.tick()
    elif abandon == 'malformed':
        message = joy(teleop.now)
        message.axes = []
        teleop.joy_cb(message)
    else:
        teleop._base_state_cb(state(teleop.now, generation=2))
    teleop.joy_cb(joy(teleop.now, rb=True, linear=1.0))
    teleop.tick()
    assert teleop.messages[-1].linear.x == 0.0
    teleop.now += .02
    teleop.joy_cb(joy(teleop.now))
    teleop.now += .02
    teleop.joy_cb(joy(teleop.now, rb=True, linear=1.0))
    teleop.tick()
    assert teleop.messages[-1].linear.x > 0.0


def test_cached_joystick_drive_is_cleared_before_power_service_dispatch(teleop):
    teleop._base_state_cb(state(teleop.now))
    teleop.joy_cb(joy(teleop.now))
    teleop.joy_cb(joy(teleop.now, rb=True, linear=1.0))
    cancel_done(teleop)
    teleop.tick()
    assert teleop.lin_cmd > 0.0
    client = power_client(teleop)
    original = client.call_async

    def dispatch(request):
        assert (teleop.lin_tgt, teleop.ang_tgt, teleop.lin_cmd, teleop.ang_cmd) == (0.0,) * 4
        return original(request)

    client.call_async = dispatch
    teleop.joy_cb(joy(teleop.now, True, True, True, True, linear=1.0))
    assert len(client.calls) == 1


def test_clock_rollback_drops_deadman_and_cached_drive_target(teleop):
    teleop.joy_cb(joy(teleop.now, rb=True, linear=1.0))
    teleop.tick()
    previous = teleop.messages[-1].linear.x
    assert previous > 0.0
    teleop.now -= 0.1
    teleop.tick()
    assert not teleop.active
    assert teleop.lin_tgt == 0.0
    assert teleop.messages[-1].linear.x < previous


@pytest.mark.parametrize('field', ['lidar_scan_age', 'telemetry_age'])
def test_queued_base_state_age_is_added_to_measured_age_before_toggle(teleop, field):
    teleop._base_state_cb(state(teleop.now - .48, **{field: .1}))
    teleop.now += .01
    chord(teleop)
    cancel_done(teleop)
    assert not power_client(teleop).calls


def goal_info(number):
    return SimpleNamespace(goal_id=SimpleNamespace(uuid=list(UUID(int=number).bytes)))


def nav_status(teleop, name, *goals):
    teleop.subscriptions[f'/{name}/_action/status'](SimpleNamespace(status_list=[
        SimpleNamespace(goal_info=goal_info(number), status=code)
        for number, code in goals]))


def nav_reply(teleop, name, code=0, goals=()):
    teleop.nav_cancels[name].futures[-1].finish(SimpleNamespace(
        return_code=code, goals_canceling=[goal_info(number) for number in goals]))


ACTIONS = ('navigate_to_pose', 'navigate_through_poses')


@pytest.mark.parametrize('name', ACTIONS)
@pytest.mark.parametrize('code', [1, 2, 3, 99])
def test_empty_status_never_excuses_a_rejected_cancel(teleop, name, code):
    nav_status(teleop, name)  # cached before takeover
    teleop.joy_cb(joy(teleop.now, rb=True))
    nav_status(teleop, name)  # receipt after the request is not producer freshness
    for action in ACTIONS:
        nav_reply(teleop, action, code if action == name else 0)
    teleop.joy_cb(joy(teleop.now))
    teleop.tick()
    assert teleop._takeover_pending
    assert teleop.messages[-1].linear.x == teleop.messages[-1].angular.z == 0.
    assert [m for m in teleop.messages if hasattr(m, 'data')][-1].data is False


@pytest.mark.parametrize('name', ACTIONS)
@pytest.mark.parametrize('terminal', [4, 5, 6])
def test_cancel_ack_waits_for_matching_terminal_and_both_endpoints(teleop, name, terminal):
    nav_status(teleop, name, (1, 2))
    teleop.joy_cb(joy(teleop.now, rb=True))
    for action in ACTIONS:
        nav_reply(teleop, action, goals=(1,) if action == name else ())
    teleop.joy_cb(joy(teleop.now))
    for code in (1, 2, 3):
        nav_status(teleop, name, (1, code), (2, terminal))
        assert teleop._takeover_pending
    nav_status(teleop, name)  # disappearance is not terminal evidence
    teleop.now += .3
    teleop.tick()
    assert teleop._takeover_pending
    assert len(teleop.nav_cancels[name].calls) == 1  # accepted request awaits terminal
    nav_status(teleop, name, (1, terminal))
    assert not teleop._takeover_pending
    assert not teleop.active and teleop.lin_tgt == teleop.lin_cmd == 0.
    teleop.tick()
    count = len([m for m in teleop.messages if hasattr(m, 'linear')])
    teleop.tick()
    assert len([m for m in teleop.messages if hasattr(m, 'linear')]) == count


def test_terminal_before_reply_is_correlated_but_pre_takeover_cache_is_not(teleop):
    name = ACTIONS[0]
    nav_status(teleop, name, (1, 5))
    teleop.joy_cb(joy(teleop.now, rb=True))
    nav_status(teleop, name, (2, 5))
    nav_reply(teleop, name, goals=(1, 2))
    nav_reply(teleop, ACTIONS[1])
    assert teleop._takeover_pending
    nav_status(teleop, name, (1, 5))
    assert not teleop._takeover_pending


@pytest.mark.parametrize('new_takeover', ['rb', 'generation', 'disconnect'])
def test_old_callback_cannot_complete_a_new_generation_or_forget_unresolved_goals(teleop, new_takeover):
    teleop._base_state_cb(state(teleop.now))
    teleop.joy_cb(joy(teleop.now, rb=True))
    nav_reply(teleop, ACTIONS[0], goals=(1,))
    old = teleop.nav_cancels[ACTIONS[1]].futures[-1]
    if new_takeover == 'rb':
        teleop.joy_cb(joy(teleop.now))
        teleop.joy_cb(joy(teleop.now, rb=True))
    else:
        teleop._base_state_cb(state(teleop.now, generation=2) if new_takeover == 'generation'
                              else state(teleop.now, link_connected=False))
    old.finish(SimpleNamespace(return_code=0, goals_canceling=[]))
    assert teleop._takeover_pending
    cancel_done(teleop)
    assert teleop._takeover_pending  # UUID returned by old request still unresolved
    nav_status(teleop, ACTIONS[0], (1, 5))
    assert not teleop._takeover_pending
    if new_takeover != 'rb':
        assert not teleop.active and teleop.lin_cmd == teleop.lin_tgt == 0.


@pytest.mark.parametrize('failure', ['dispatch', 'result', 'never'])
def test_cancel_failures_retry_with_bounded_pending_requests_and_ignore_late_reply(teleop, failure):
    client = teleop.nav_cancels[ACTIONS[0]]
    call_async = client.call_async
    if failure == 'dispatch':
        client.call_async = lambda request: (_ for _ in ()).throw(RuntimeError('failed'))
    teleop.joy_cb(joy(teleop.now, rb=True))
    old = client.futures[-1] if client.futures else None
    if failure == 'result':
        old.finish(error=RuntimeError('lost result'))
    nav_reply(teleop, ACTIONS[1])
    teleop.joy_cb(joy(teleop.now))
    client.call_async = call_async
    for _ in range(5):
        teleop.now += .3
        teleop.tick()
        assert teleop._takeover_pending
        assert len(client.pending) <= 1
        assert teleop.messages[-1].linear.x == teleop.messages[-1].angular.z == 0.
    if old is not None:
        old.finish(SimpleNamespace(return_code=0, goals_canceling=[]))
        assert teleop._takeover_pending
    nav_reply(teleop, ACTIONS[0])
    assert not teleop._takeover_pending
    assert not teleop.active and teleop.lin_cmd == teleop.lin_tgt == 0.


def test_restarted_teleop_requires_its_own_reply_and_keeps_deadman_semantics(teleop):
    teleop.joy_cb(joy(teleop.now, rb=True))
    old = teleop.nav_cancels[ACTIONS[0]].futures[-1]
    restarted = type(teleop)()
    for name in ACTIONS:
        nav_status(restarted, name)
    restarted.joy_cb(joy(restarted.now, rb=True, linear=1.))
    restarted.tick()
    assert not restarted.active and restarted.lin_cmd == 0.
    assert all(not client.calls for client in restarted.nav_cancels.values())
    restarted.now += .02
    restarted.joy_cb(joy(restarted.now))
    restarted.now += .02
    restarted.joy_cb(joy(restarted.now, rb=True, linear=1.))
    restarted.tick()
    assert restarted.active and restarted.lin_cmd > 0.
    old.finish(SimpleNamespace(return_code=0, goals_canceling=[]))
    restarted.joy_cb(joy(restarted.now))
    for _ in range(30):
        restarted.tick()
    assert restarted._takeover_pending and not restarted.active
    assert restarted.lin_cmd == 0.
    cancel_done(restarted)
    assert not restarted._takeover_pending


def test_joy_loss_then_late_cancellation_never_restores_drive_or_manual_bypass(teleop):
    teleop.joy_cb(joy(teleop.now, rb=True, linear=1.))
    teleop.tick()
    teleop.now += .5
    for _ in range(30):
        teleop.tick()
    cancel_done(teleop)
    teleop.tick()
    assert not teleop.active and not teleop.deadman_was_down
    assert teleop.lin_tgt == teleop.lin_cmd == 0.
    assert [m for m in teleop.messages if hasattr(m, 'data')][-1].data is False
    counts = [len(client.calls) for client in teleop.nav_cancels.values()]
    teleop.joy_cb(joy(teleop.now, rb=True, linear=1.))
    assert not teleop.active and teleop.lin_tgt == teleop.lin_cmd == 0.
    assert [len(client.calls) for client in teleop.nav_cancels.values()] == counts
    teleop.now += .02
    teleop.joy_cb(joy(teleop.now))
    teleop.now += .02
    teleop.joy_cb(joy(teleop.now, rb=True, linear=1.))
    assert teleop.active
    assert [len(client.calls) for client in teleop.nav_cancels.values()] == [n + 1 for n in counts]


def test_goal_accepted_after_empty_cancel_snapshot_is_canceled_during_manual_hold(teleop):
    teleop.joy_cb(joy(teleop.now, rb=True, linear=1.))
    cancel_done(teleop)
    assert not teleop._takeover_pending
    nav_status(teleop, ACTIONS[1], (1, 1))
    assert teleop._takeover_pending
    assert all(len(client.calls) == 2 for client in teleop.nav_cancels.values())
    cancel_done(teleop)
    assert teleop._takeover_pending
    teleop.joy_cb(joy(teleop.now))
    nav_status(teleop, ACTIONS[1], (1, 5))
    assert not teleop._takeover_pending and not teleop.active


def test_completed_takeover_does_not_cancel_a_later_explicit_goal(teleop):
    teleop.joy_cb(joy(teleop.now, rb=True))
    cancel_done(teleop)
    teleop.joy_cb(joy(teleop.now))
    teleop.tick()
    nav_status(teleop, ACTIONS[0], (2, 1))
    assert not teleop._takeover_pending
    assert all(len(client.calls) == 1 for client in teleop.nav_cancels.values())


def test_goal_already_terminal_before_first_takeover_does_not_stay_unresolved(teleop):
    nav_status(teleop, ACTIONS[0], (1, 2))
    nav_status(teleop, ACTIONS[0], (1, 4))
    teleop.joy_cb(joy(teleop.now, rb=True))
    cancel_done(teleop)
    assert not teleop._takeover_pending


def test_empty_success_cannot_erase_an_observed_active_goal(teleop):
    nav_status(teleop, ACTIONS[0], (1, 2))
    teleop.joy_cb(joy(teleop.now, rb=True))
    cancel_done(teleop)
    nav_status(teleop, ACTIONS[0])
    assert teleop._takeover_pending
    nav_status(teleop, ACTIONS[0], (1, 5))
    assert not teleop._takeover_pending


def test_new_goal_while_awaiting_terminal_gets_another_cancel(teleop):
    teleop.joy_cb(joy(teleop.now, rb=True))
    nav_reply(teleop, ACTIONS[0], goals=(1,))
    nav_reply(teleop, ACTIONS[1])
    nav_status(teleop, ACTIONS[0], (1, 3), (2, 2))
    teleop.now += .3
    teleop.tick()
    assert len(teleop.nav_cancels[ACTIONS[0]].calls) == 2
    nav_reply(teleop, ACTIONS[0], goals=(2,))
    nav_status(teleop, ACTIONS[0], (1, 5))
    assert teleop._takeover_pending
    nav_status(teleop, ACTIONS[0], (2, 5))
    assert not teleop._takeover_pending


def test_unknown_goal_status_is_not_terminal_evidence(teleop):
    nav_status(teleop, ACTIONS[0], (1, 0))
    teleop.joy_cb(joy(teleop.now, rb=True))
    cancel_done(teleop)
    assert teleop._takeover_pending


@pytest.mark.parametrize('change', ['generation', 'disconnect'])
def test_finished_takeover_session_changes_do_not_cancel_later_autonomy(teleop, change):
    teleop._base_state_cb(state(teleop.now))
    teleop.joy_cb(joy(teleop.now, rb=True))
    cancel_done(teleop)
    teleop.joy_cb(joy(teleop.now))
    teleop.tick()
    assert not teleop.was_pub and not teleop._takeover_pending
    nav_status(teleop, ACTIONS[0], (10, 2))
    counts = [len(client.calls) for client in teleop.nav_cancels.values()]
    teleop._base_state_cb(state(teleop.now, generation=2) if change == 'generation'
                          else state(teleop.now, link_connected=False))
    teleop.tick()
    assert [len(client.calls) for client in teleop.nav_cancels.values()] == counts
    assert not teleop._takeover_pending and not teleop.was_pub


@pytest.mark.parametrize('change', ['generation', 'disconnect'])
@pytest.mark.parametrize('phase', ['unresolved', 'held', 'ramp', 'zero_tail', 'fault'])
def test_live_takeover_session_changes_fence_using_pre_mutation_state(teleop, change, phase):
    teleop._base_state_cb(state(teleop.now))
    teleop.joy_cb(joy(teleop.now, rb=True, linear=1. if phase == 'ramp' else 0.))
    if phase != 'unresolved':
        cancel_done(teleop)
    if phase in ('ramp', 'zero_tail'):
        teleop.tick()
        teleop.joy_cb(joy(teleop.now))
    generation = teleop._takeover_generation
    message = state(teleop.now, generation=2) if change == 'generation' else state(
        teleop.now, link_connected=False)
    if phase == 'fault':
        message.dock_state = 'FAULT_STOPPED'
    teleop._base_state_cb(message)
    assert teleop._takeover_generation == generation + 1
    assert teleop._takeover_pending and not teleop.active
    assert teleop.lin_cmd == teleop.lin_tgt == 0.
    counts = [len(client.calls) for client in teleop.nav_cancels.values()]
    teleop._base_state_cb(message)
    assert [len(client.calls) for client in teleop.nav_cancels.values()] == counts
    cancel_done(teleop)
    assert not teleop._takeover_pending and not teleop.active


@pytest.mark.parametrize('unavailable', [False, True])
def test_cancel_retry_deadline_resets_on_clock_rewind(teleop, unavailable):
    client = teleop.nav_cancels[ACTIONS[0]]
    client.ready = not unavailable
    teleop.joy_cb(joy(teleop.now, rb=True))
    nav_reply(teleop, ACTIONS[1])
    old = client.futures[-1] if client.futures else None
    count = len(client.calls)
    teleop.now -= 10.
    client.ready = True
    teleop.tick()
    assert len(client.calls) == count + 1
    assert len(client.pending) == 1
    if old is not None:
        old.finish(SimpleNamespace(return_code=0, goals_canceling=[]))
        assert teleop._takeover_pending
    nav_reply(teleop, ACTIONS[0])
    assert not teleop._takeover_pending and not teleop.active


@pytest.mark.parametrize('name', ACTIONS)
@pytest.mark.parametrize('reactivation', [False, True])
def test_positive_status_supersedes_pending_cancel_reply_in_actual_callbacks(teleop, name, reactivation):
    if reactivation:
        nav_status(teleop, name, (1, 2))
    teleop.joy_cb(joy(teleop.now, rb=True))
    other = next(action for action in ACTIONS if action != name)
    nav_reply(teleop, other)
    old = teleop.nav_cancels[name].futures[-1]
    if reactivation:
        nav_status(teleop, name, (1, 5))
    nav_status(teleop, name, (1, 2))
    old.finish(SimpleNamespace(return_code=0, goals_canceling=[]))
    nav_status(teleop, name, (1, 5))
    assert teleop._takeover_pending  # old response cannot resurrect superseded evidence
    teleop.tick()
    assert len(teleop.nav_cancels[name].calls) == 2
    nav_reply(teleop, name)
    assert not teleop._takeover_pending
