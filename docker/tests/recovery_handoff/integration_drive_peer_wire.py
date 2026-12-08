"""Opt-in loopback peer/expiry faults at the actual bridge writer."""
import json
import os
from pathlib import Path
import socket
import sys
import time
from uuid import uuid4

from geometry_msgs.msg import Twist
from nav2_msgs.action import FollowPath
import pytest

from patrolbot_bridge.drive_generations import ManualOwner

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'ros2_ws/src/patrolbot_bridge/test'))
from test_fake_sbc_integration import build_harness, wait_until

pytestmark = pytest.mark.skipif(os.environ.get('PATROLBOT_RUN_INTEGRATION') != '1',
                               reason='requires isolated ROS/native fixture')


@pytest.fixture(autouse=True)
def require_isolation():
    assert os.environ.get('PATROLBOT_ISOLATED_TEST') == '1'
    assert int(os.environ['ROS_DOMAIN_ID']) >= 90
    assert {p.name for p in Path('/sys/class/net').iterdir()} == {'lo'}


@pytest.mark.parametrize('phase,fault', [('active', 'peer'), ('pending', 'peer'),
                                        ('closed', 'peer'), ('active', 'connection'),
                                        ('active', 'expiry')])
def test_peer_boundary_at_real_writer(tmp_path, monkeypatch, phase, fault):
    monkeypatch.setenv('PATROLBOT_STATE_DIR', str(tmp_path))
    started = time.monotonic()
    authority = object()
    peer, consumer = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    try:
        with build_harness(test_drive_authority=authority) as (fake, bridge, _, __):
            assert fake.port not in (7000, 7272)
            gate = bridge._drive_generations
            gate.watch_peer(authority, consumer, tmp_path / 'hold')
            parent = gate.open_parent(authority, 'navigate_to_pose', uuid4())
            follow = gate.reserve_child(authority, parent, uuid4(), action='follow_path')
            follow_holder = gate.begin(authority, follow, 'follow', parent=parent,
                                       accepted_child=follow.child)
            assert follow_holder is not None
            result = FollowPath.Result()
            result.error_code = result.FAILED_TO_MAKE_PROGRESS
            armed = time.monotonic()
            assert gate.progress_failed(authority, parent, follow, follow.child, result)
            follow_receipt = gate.close(authority, follow_holder, follow)
            assert follow_receipt is not None
            backup = gate.reserve_child(authority, parent, uuid4(), action='backup')
            holder = receipt = None
            command = Twist(); command.linear.x = -.05

            def wire():
                with fake._lock:
                    return [(session, line) for session, line in fake.received
                            if line.startswith('DRIVE:')]

            assert wait_until(lambda: any(line == 'DRIVE:0.0:0.0' for _, line in wire()))

            if phase != 'pending':
                holder = gate.admit(authority, follow_receipt, backup, 'backup', parent=parent,
                                    accepted_child=backup.child)
                assert holder is not None
                assert bridge.cmd_vel_callback(command, drive_holder=holder) is True
                assert wait_until(lambda: any(line == 'DRIVE:-0.05:0.0' for _, line in wire()))
            if phase == 'closed':
                receipt = gate.close(authority, holder, backup)
                assert receipt is not None
            pending = gate.reserve_child(authority, parent, uuid4())
            assert pending is not None
            before = len(wire())
            session = bridge._session_generation
            if fault == 'peer':
                peer.close()  # No retirement RPC and no more command callbacks.
            elif fault == 'connection':
                fake.telemetry_paused = True
            assert wait_until(lambda: gate.peer_status(authority)['closed'],
                              timeout=62. if fault == 'expiry' else 3.)
            state = gate.peer_status(authority)
            if fault == 'connection':
                assert wait_until(lambda: bridge._session_generation > session)
                fake.telemetry_paused = False
            else:
                assert state['local_zero_written']
                assert wait_until(lambda: any(line == 'DRIVE:0.0:0.0' for _, line in wire()[before:]))
            if fault == 'expiry':
                assert 60. <= state['closed_at'] - armed < 62.
            assert state['reason'] == {'peer': 'peer_loss', 'connection': 'connection_loss',
                                       'expiry': 'expiry'}[fault]
            # The retained callback and a delayed accepted child stay inert.
            assert bridge.cmd_vel_callback(command, drive_holder=holder) is False
            assert gate.begin(authority, pending, 'late', parent=parent,
                              accepted_child=pending.child) is None
            assert gate.admit(authority, receipt, ManualOwner('physical'), 'fresh') is None
            assert gate.retire_parent(authority, object()) is None
            close_receipt = gate.retire_parent(authority, parent)
            assert (close_receipt is not None) == state['local_zero_written']
            assert gate.retire_parent(authority, parent) is None  # lost ack cannot be reminted
            assert gate.open_parent(authority, 'navigate_to_pose', uuid4(), receipt=close_receipt) is None
            assert bridge.cmd_vel_callback(Twist()) is True  # independent safety stop
            assert wait_until(lambda: len(wire()) > before)
            assert all(line == 'DRIVE:0.0:0.0' for _, line in wire()[before:])
            # Fake telemetry has always reported zero; this is fresh feedback,
            # not causal or physical proof that the DRIVE was applied.
            feedback_after = time.monotonic()
            assert wait_until(lambda: bridge._pose_at > feedback_after)
            assert bridge._vx == bridge._vth == 0.
            print(json.dumps(dict(phase=phase, fault=fault, parent=parent.goal.hex,
                                  child=backup.child.hex, local_zero_written=state['local_zero_written'],
                                  peer_received=wire()[before:], feedback_at=bridge._pose_at,
                                  feedback='synthetic, zero before and after', port=fake.port,
                                  closed_at=state['closed_at'], armed_at=armed)))
            assert time.monotonic() - started < 120.
    finally:
        peer.close()
        consumer.close()


def test_real_bridge_restart_has_no_automatic_admission(tmp_path, monkeypatch):
    monkeypatch.setenv('PATROLBOT_STATE_DIR', str(tmp_path))
    old_receipt = None
    for restart in (False, True):
        authority = object()
        peer, consumer = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        try:
            with build_harness(test_drive_authority=authority) as (fake, bridge, _, __):
                gate = bridge._drive_generations
                gate.watch_peer(authority, consumer, tmp_path / 'hold')
                parent = gate.open_parent(authority, 'navigate_to_pose', uuid4(), receipt=old_receipt)
                if restart:
                    assert parent is None and gate._boundary['reason'] == 'restart'
                    assert gate.admit(authority, old_receipt, ManualOwner('web'), 'fresh') is None
                    assert bridge.cmd_vel_callback(Twist()) is True
                else:
                    assert parent is not None
                    old_receipt = gate.retire_parent(authority, parent)
                    assert old_receipt is not None
        finally:
            peer.close()
            consumer.close()


def test_real_bridge_shutdown_closes_writer_and_watchdog(tmp_path, monkeypatch):
    monkeypatch.setenv('PATROLBOT_STATE_DIR', str(tmp_path))
    authority = object()
    peer, consumer = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    try:
        with build_harness(test_drive_authority=authority) as (fake, bridge, _, executor):
            gate = bridge._drive_generations
            gate.watch_peer(authority, consumer, tmp_path / 'hold')
            parent = gate.open_parent(authority, 'navigate_to_pose', uuid4())
            owner = gate.reserve_child(authority, parent, uuid4(), action='backup')
            holder = gate.begin(authority, owner, 'backup', parent=parent, accepted_child=owner.child)
            command = Twist(); command.linear.x = -.05
            assert bridge.cmd_vel_callback(command, drive_holder=holder) is True

            def drives():
                with fake._lock:
                    return [line for _, line in fake.received if line.startswith('DRIVE:')]

            assert wait_until(lambda: 'DRIVE:-0.05:0.0' in drives())
            executor.remove_node(bridge)
            started = time.monotonic()
            bridge.destroy_node()
            assert time.monotonic() - started < 5.
            assert gate.peer_status(authority)['reason'] == 'shutdown'
            assert gate.peer_status(authority)['local_zero_written']
            assert not gate._peer_thread.is_alive() and gate._peer.fileno() == -1
            assert bridge._workers_stopped and all(not t.is_alive() for t in bridge._worker_threads)
            assert wait_until(lambda: drives()[-1] == 'DRIVE:0.0:0.0')
            assert not gate.allows_locked(holder)
            bridge.destroy_node()  # teardown remains idempotent
    finally:
        peer.close()
        consumer.close()
