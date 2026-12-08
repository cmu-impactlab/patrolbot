import os
import shutil
import socket
import subprocess
import tempfile
import threading
import time
import unittest
from pathlib import Path

import pytest

from supervisor import ProductionAdapter, ResetError, Store, Supervisor, SSH_CONFIG

RID = '123e4567-e89b-42d3-a456-426614174000'
NEXT_ID = '123e4567-e89b-42d3-a456-426614174001'


class FakeAdapter:
    def __init__(self):
        self.calls = []

    def capability(self):
        return True

    def capture(self, post=False):
        raise AssertionError('Emergency reset must not read robot telemetry')

    def wait_healthy(self):
        raise AssertionError('Emergency reset must not wait for robot readiness')

    def stop_pi(self):
        self.calls.append('stop_pi')

    def restart_sbc(self):
        self.calls.append('restart_sbc')

    def restart_pi(self):
        self.calls.append('restart_pi')

    def restart_web_bridge(self):
        self.calls.append('restart_web_bridge')


class SupervisorTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.store = Store(Path(self.tmp.name) / 'state.sqlite3')

    def tearDown(self):
        self.tmp.cleanup()

    def wait_state(self, rid):
        deadline = time.monotonic() + 2
        while time.monotonic() < deadline:
            row = self.store.get(rid)
            if row and row[1] in ('failed', 'succeeded', 'uncertain'):
                return row[1]
            time.sleep(.01)
        self.fail('request did not reach a terminal state')

    def test_reset_has_no_robot_preconditions_or_postconditions(self):
        adapter = FakeAdapter()
        supervisor = Supervisor(adapter, self.store)
        self.assertEqual(supervisor.submit(RID)['request_id'], RID)
        self.assertEqual(self.wait_state(RID), 'succeeded')
        self.assertEqual(adapter.calls, ['stop_pi', 'restart_sbc', 'restart_pi', 'restart_web_bridge'])

    def test_partial_failure_still_attempts_both_computers_and_allows_explicit_new_reset(self):
        adapter = FakeAdapter()
        def fail():
            adapter.calls.append('restart_sbc')
            raise ResetError('connection lost')
        adapter.restart_sbc = fail
        supervisor = Supervisor(adapter, self.store)
        supervisor.submit(RID)
        self.assertEqual(self.wait_state(RID), 'uncertain')
        self.assertEqual(adapter.calls, ['stop_pi', 'restart_sbc', 'restart_pi', 'restart_web_bridge'])
        self.assertEqual(supervisor.submit(RID)['state'], 'uncertain')
        self.assertEqual(len(adapter.calls), 4)
        supervisor.submit(NEXT_ID)
        self.assertEqual(self.wait_state(NEXT_ID), 'uncertain')
        self.assertEqual(len(adapter.calls), 8)
        self.assertEqual(self.store.get(RID)[1], 'uncertain')

    def test_overlapping_resets_are_rejected(self):
        adapter = FakeAdapter()
        entered, release = threading.Event(), threading.Event()
        def stop():
            adapter.calls.append('stop_pi')
            entered.set()
            release.wait(2)
        adapter.stop_pi = stop
        supervisor = Supervisor(adapter, self.store)
        supervisor.submit(RID)
        self.assertTrue(entered.wait(1))
        try:
            self.assertEqual(supervisor.submit(NEXT_ID)['state'], 'busy')
            self.assertIsNone(self.store.get(NEXT_ID))
        finally:
            release.set()
        self.assertEqual(self.wait_state(RID), 'succeeded')


def test_interrupted_supervisor_records_unknown_without_automatically_retrying(tmp_path):
    store = Store(tmp_path / 'state.sqlite3')
    store.write(RID, 'running', 'restarting SBC')
    adapter = FakeAdapter()
    Supervisor(adapter, store)
    assert store.get(RID)[1] == 'uncertain'
    assert adapter.calls == []


def test_duplicate_finished_request_does_not_repeat_reset(tmp_path):
    store = Store(tmp_path / 'state.sqlite3')
    store.write(RID, 'succeeded', 'complete')
    adapter = FakeAdapter()
    supervisor = Supervisor(adapter, store)
    assert supervisor.submit(RID)['state'] == 'succeeded'
    assert adapter.calls == []


def test_capability_recovers_after_local_management_configuration_becomes_available(tmp_path):
    ready = threading.Event()
    adapter = FakeAdapter()
    adapter.capability = ready.is_set
    supervisor = Supervisor(adapter, Store(tmp_path / 'state.sqlite3'))
    assert supervisor.available is False
    ready.set()
    deadline = time.monotonic() + 6
    while not supervisor.available and time.monotonic() < deadline:
        time.sleep(.01)
    assert supervisor.available is True
    assert adapter.calls == [] and supervisor.store.latest() is None


def test_pi_reset_stops_old_command_publishers_before_starting_existing_containers():
    adapter = ProductionAdapter(); calls = []
    adapter.run = lambda argv, **kw: calls.append(argv)
    adapter.stop_pi(); adapter.restart_pi(); adapter.restart_web_bridge()
    assert calls == [
        ['/usr/bin/docker', 'stop', '--time', '10', 'patrolbot-bridge', 'patrolbot-navigation', 'patrolbot-bringup'],
        ['/usr/bin/docker', 'restart', '--time', '10', 'patrolbot-bringup', 'patrolbot-bridge', 'patrolbot-navigation'],
        ['/usr/bin/docker', 'restart', '--time', '10', 'patrolbot-web-bridge']]


def test_capability_does_not_require_running_ros_or_reachable_sbc(monkeypatch):
    monkeypatch.setattr(Path, 'is_file', lambda self: True)
    adapter = ProductionAdapter()
    adapter.run = lambda *a, **k: (_ for _ in ()).throw(AssertionError('must not probe robot'))
    assert adapter.capability()
    monkeypatch.setattr(Path, 'is_file', lambda self: self != SSH_CONFIG)
    assert not adapter.capability()


def test_sbc_wrapper_rejects_arbitrary_command(tmp_path):
    marker = tmp_path / 'must-not-exist'
    result = subprocess.run(['sh', str(Path(__file__).with_name('sbc-command.sh'))],
        env={**os.environ, 'SSH_ORIGINAL_COMMAND': f'restart; touch {marker}'}, capture_output=True)
    assert result.returncode == 64 and not marker.exists()


# Rewrite fixed executable paths only in the test copy; production has no overrides.
@pytest.fixture
def sbc_wrapper(tmp_path):
    def executable(name, body):
        path = tmp_path / name
        path.write_text('#!/bin/sh\nset -eu\n' + body)
        path.chmod(0o755)
        return path

    executable('systemctl', '''
case "$*" in
    '--user restart patrolbot-server.service')
        printf x >> "$TEST_DIR/restarts"
        [ "${HANG_RESTART:-0}" = 0 ] || exec /bin/sleep 60
        exit "${RESTART_STATUS:-0}" ;;
    '--user show patrolbot-server.service --property=LoadState')
        echo LoadState=loaded ;;
    '--user show patrolbot-server.service --property=ActiveState --property=MainPID')
        printf x >> "$TEST_DIR/shows"
        [ "${SHOW_STATUS:-0}" = 0 ] || exit 1
        if [ "${REPLACE_BEFORE:-0}" = 1 ] && [ "$(wc -c < "$TEST_DIR/shows")" -ge 2 ]; then
            touch "$TEST_DIR/replaced"
        fi
        if [ -f "$TEST_DIR/replaced" ]; then
            echo ActiveState=active; echo MainPID=99999
        else
            cat "$TEST_DIR/state"
        fi ;;
    *) exit 99 ;;
esac
''')
    executable('ss', '''
[ "$*" = '-4 -lntp' ] || exit 99
printf x >> "$TEST_DIR/polls"
[ "${HANG_SS:-0}" = 0 ] || exec /bin/sleep 60
[ "${REPLACE_PID:-0}" = 0 ] || touch "$TEST_DIR/replaced"
[ "${LOSE_STATE:-0}" = 0 ] || printf 'ActiveState=inactive\nMainPID=0\n' > "$TEST_DIR/state"
[ "$(wc -c < "$TEST_DIR/polls")" -ge "${DELAY_POLLS:-1}" ] || exit 0
cat "$TEST_DIR/listeners"
exit "${SS_STATUS:-0}"
''')
    executable('sleep', 'exec /bin/sleep 0.02\n')
    for name in ('timeout', 'gnutimeout'):
        command = shutil.which(name)
        if command:
            executable(name, '[ "$1 $2 $3" = "-s KILL 40" ] || exit 99\nshift 3\n'
                       f'exec "{command}" -s KILL "${{TEST_DEADLINE:-0.3}}" "$@"\n')
    (tmp_path / 'state').write_text('MainPID=1234\nActiveState=active\n')
    (tmp_path / 'listeners').write_text('LISTEN 0 5 0.0.0.0:7272 *:* users:(("server",pid=1234,fd=3))\n')
    script = Path(__file__).with_name('sbc-command.sh').read_text().replace(
        'PATH=/usr/sbin:/usr/bin:/sbin:/bin', f'PATH={tmp_path}:/usr/bin:/bin').replace(
        '/bin/systemctl', str(tmp_path / 'systemctl'))
    wrapper = executable('wrapper', script.removeprefix('#!/bin/sh\n'))

    def run(command='restart', **env):
        return subprocess.run(['/bin/sh', str(wrapper)], capture_output=True, text=True,
                              env={**os.environ, 'TEST_DIR': str(tmp_path),
                                   'SSH_ORIGINAL_COMMAND': command, **env}, timeout=44)
    return run


@pytest.mark.parametrize('address', ['10.0.0.1', '0.0.0.0', '*'])
def test_sbc_waits_for_owned_listener(sbc_wrapper, tmp_path, address):
    (tmp_path / 'listeners').write_text('State Recv-Q Send-Q Local Address:Port Peer Address:Port\n'
        f'LISTEN 0 5 {address}:7272 *:* users:(("server",pid=1234,fd=3))\n')
    assert sbc_wrapper(DELAY_POLLS='3').returncode == 0
    assert (tmp_path / 'restarts').read_text() == 'x'
    assert (tmp_path / 'polls').read_text() == 'xxx'
    assert len((tmp_path / 'shows').read_text()) == 7  # initial + before/after each inspection


@pytest.mark.parametrize('listener', [
    '',
    'LISTEN 0 5 127.0.0.1:7272 *:* users:(("server",pid=1234,fd=3))',
    'LISTEN 0 5 10.0.0.2:7272 *:* users:(("server",pid=1234,fd=3))',
    'LISTEN 0 5 [::]:7272 *:* users:(("server",pid=1234,fd=3))',
    'LISTEN 0 5 *:17272 *:* users:(("server",pid=1234,fd=3))',
    'ESTAB 0 5 *:7272 *:* users:(("server",pid=1234,fd=3))',
    'LISTEN 0 5 *:9999 10.0.0.1:7272 users:(("server",pid=1234,fd=3))',
    'LISTEN 0 5 *:7272 *:*',
    'LISTEN 0 5 *:7272 *:* users:(("server",pid=12345,fd=3))',
    'LISTEN 0 5 *:7272 *:* users:(("server",pid=1234,fd=3),("other",pid=99,fd=4))',
    'LISTEN 0 5 *:7272 *:* users:(("server",pid=1234,fd=3))\n'
    'LISTEN 0 5 127.0.0.1:7272 *:* users:(("other",pid=99,fd=4))',
])
def test_sbc_rejects_unusable_or_unowned_listener(sbc_wrapper, tmp_path, listener):
    (tmp_path / 'listeners').write_text(listener + '\n')
    assert sbc_wrapper().returncode == 75


@pytest.mark.parametrize('state', ['ActiveState=inactive\nMainPID=1234\n',
                                   'ActiveState=activating\nMainPID=1234\n',
                                   'ActiveState=active\nMainPID=0\n',
                                   'ActiveState=active\n', ''])
def test_sbc_requires_active_service_pid(sbc_wrapper, tmp_path, state):
    (tmp_path / 'state').write_text(state)
    assert sbc_wrapper().returncode == 75
    assert not (tmp_path / 'polls').exists()


def test_sbc_rejects_pid_replaced_during_listener_inspection(sbc_wrapper, tmp_path):
    assert sbc_wrapper(REPLACE_PID='1').returncode == 75
    assert (tmp_path / 'polls').read_text() == 'x'


@pytest.mark.parametrize('env', [{'SS_STATUS': '1'}, {'RESTART_STATUS': '1'},
                                 {'HANG_SS': '1'}, {'HANG_RESTART': '1'}, {'SHOW_STATUS': '1'}])
def test_sbc_inspection_and_restart_failures_are_bounded(sbc_wrapper, env):
    before = time.monotonic()
    assert sbc_wrapper(**env).returncode == 75
    assert time.monotonic() - before < 3


def test_sbc_real_deadline_bounds_hung_inspector(sbc_wrapper):
    before = time.monotonic()
    assert sbc_wrapper(HANG_SS='1', TEST_DEADLINE='40').returncode == 75
    assert 39 <= time.monotonic() - before < 44


@pytest.mark.parametrize('command', ['', 'restart now', ' restart', 'restart\n', 'status; id', '$(id)'])
def test_sbc_only_accepts_exact_commands(sbc_wrapper, tmp_path, command):
    assert sbc_wrapper(command).returncode == 64
    assert not (tmp_path / 'restarts').exists()


def test_sbc_status_remains_load_state_only(sbc_wrapper, tmp_path):
    result = sbc_wrapper('status')
    assert result.returncode == 0 and result.stdout == 'LoadState=loaded\n'
    assert not (tmp_path / 'restarts').exists()
    assert not (tmp_path / 'polls').exists()


def test_sbc_ssh_timeout_allows_remote_deadline_and_connection_setup():
    calls = []
    adapter = ProductionAdapter()
    adapter.run = lambda argv, **kw: calls.append((argv, kw))
    adapter.restart_sbc()
    assert calls == [(['/usr/bin/ssh', '-F', str(SSH_CONFIG), 'patrolbot-reset-sbc', 'restart'],
                      {'timeout': 50})]


def test_sbc_inspector_with_isolated_local_passive_socket(sbc_wrapper, tmp_path):
    inspector = shutil.which('ss')
    if inspector is None:
        pytest.skip('real passive inspection requires iproute2')
    # Keep the fixture loopback-only; map its address to the SBC endpoint
    # while leaving the kernel-reported process ownership unchanged.
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as listener:
        listener.bind(('127.0.0.1', 0))
        listener.listen(1)
        port = listener.getsockname()[1]
        (tmp_path / 'state').write_text(f'ActiveState=active\nMainPID={os.getpid()}\n')
        (tmp_path / 'ss').write_text('#!/bin/sh\n[ "$*" = "-4 -lntp" ] || exit 99\n' +
            f'{inspector} -4 -lntp "sport = :{port}" | '
            f'sed "s/127[.]0[.]0[.]1:{port} /10.0.0.1:7272 /"\n')
        assert sbc_wrapper().returncode == 0


def test_sbc_rejects_pid_replaced_before_listener_inspection(sbc_wrapper, tmp_path):
    assert sbc_wrapper(REPLACE_BEFORE='1').returncode == 75
    assert not (tmp_path / 'polls').exists()


def test_sbc_rejects_service_disappearing_during_listener_inspection(sbc_wrapper):
    assert sbc_wrapper(LOSE_STATE='1').returncode == 75
