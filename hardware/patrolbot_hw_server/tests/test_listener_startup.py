"""Exercise the installed start command without sockets, ARIA or a system manager."""
import os
from pathlib import Path
import shutil
import subprocess
import time

import pytest


SYSTEMD = Path(__file__).resolve().parents[1] / 'systemd'


def run_start(tmp_path, output, *, delayed=False, hung=False, real_bound=False, ss_status=0):
    def executable(name, content):
        path = tmp_path / name
        path.write_text('#!/bin/sh\n' + content)
        path.chmod(0o755)
        return path

    server = executable('server', 'printf "%s\\n" "$*" > "$TEST_DIR/started"\nexit 42\n')
    executable('ss', '''
[ "$*" = '-4 -lnt' ] || exit 99
printf x >> "$TEST_DIR/polls"
''' + ("trap '' TERM\n/bin/sleep 60\n" if hung else '') + (
        '[ "$(wc -c < "$TEST_DIR/polls")" -ge 3 ] || exit 0\n' if delayed else '') +
        'cat "$TEST_DIR/output"\nexit ' + str(ss_status) + '\n')
    executable('sleep', 'exec /bin/sleep 0.02\n')
    # The production deadline is tested once in real time; other failure cases
    # use a short deadline while asserting the production timeout argument.
    deadline = '20' if real_bound else '0.3'
    for name in ('timeout', 'gnutimeout'):
        command = shutil.which(name)
        if command:
            executable(name, '[ "$1 $2 $3" = "-s KILL 20" ] || exit 99\nshift 3\n'
                       f'exec "{command}" -s KILL {deadline} "$@"\n')
    (tmp_path / 'output').write_text(output)
    script = (SYSTEMD / 'start-server.sh').read_text().replace(
        'PATH=/usr/sbin:/usr/bin:/sbin:/bin',
        'PATH=' + str(tmp_path) + ':/usr/bin:/bin').replace(
        '/home/ros/patrolbot_hw_server/patrolbot_server', str(server))
    start = executable('start', script.removeprefix('#!/bin/sh\n'))
    before = time.monotonic()
    result = subprocess.run(['/bin/sh', str(start)], capture_output=True, text=True,
                            env={**os.environ, 'TEST_DIR': str(tmp_path)}, timeout=24)
    elapsed = time.monotonic() - before
    return result, elapsed


@pytest.mark.parametrize('address', ['127.0.0.1', '0.0.0.0', '*'])
def test_delayed_loopback_capable_listener_execs_server(tmp_path, address):
    result, _ = run_start(tmp_path, 'State Recv-Q Send-Q Local Address:Port Peer Address:Port\n'
                          f'LISTEN 0 1 {address}:7000 *:*\n', delayed=True)
    assert result.returncode == 42  # exec preserves normal server exit semantics
    assert (tmp_path / 'started').read_text() == '-rh 127.0.0.1 -rrtp 7000\n'
    assert (tmp_path / 'polls').read_text() == 'xxx'


@pytest.mark.parametrize('output', [
    '',
    'LISTEN 0 1 10.0.0.1:7000 *:*\n',
    'LISTEN 0 1 127.0.0.2:7000 *:*\n',
    'LISTEN 0 1 127.0.0.1:17000 *:*\n',
    'LISTEN 0 1 127.0.0.1:7272 *:*\n',
    'ESTAB 0 1 127.0.0.1:7000 *:*\n',
    'LISTEN 0 1 [::1]:7000 *:*\n',
    'LISTEN 0 1 *:7272 127.0.0.1:7000\n',
])
def test_missing_or_wrong_listener_fails_closed(tmp_path, output):
    result, elapsed = run_start(tmp_path, output)
    assert result.returncode == 75
    assert 'server not started' in result.stderr
    assert not (tmp_path / 'started').exists()
    assert elapsed < 3


def test_ss_error_cannot_report_ready(tmp_path):
    result, _ = run_start(tmp_path, 'LISTEN 0 1 127.0.0.1:7000 *:*\n', ss_status=1)
    assert result.returncode == 75
    assert not (tmp_path / 'started').exists()


def test_real_deadline_also_bounds_hung_inspection(tmp_path):
    result, elapsed = run_start(tmp_path, '', hung=True, real_bound=True)
    assert result.returncode == 75
    assert 19 <= elapsed < 24
    assert not (tmp_path / 'started').exists()


def test_unit_uses_main_process_gate_and_suppresses_timeout_retry():
    unit = (SYSTEMD / 'patrolbot-server.service').read_text()
    assert 'ExecStart=/home/ros/patrolbot_hw_server/start-server.sh\n' in unit
    assert 'RestartPreventExitStatus=75\n' in unit
    assert 'Restart=always\n' in unit
    assert 'socat-boot.service' not in unit
    script = (SYSTEMD / 'start-server.sh').read_text()
    assert (SYSTEMD / 'start-server.sh').stat().st_mode & 0o111
    assert 'ss -4 -lnt' in script
    assert '-s KILL 20 /bin/sh' in script
