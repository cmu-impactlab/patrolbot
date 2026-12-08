"""Consumer liveness is independent of retirement RPCs and command callbacks."""
from contextlib import contextmanager
import socket
import time
from types import SimpleNamespace
from unittest.mock import Mock
from uuid import uuid4

import pytest

from patrolbot_bridge.drive_generations import DriveGenerations, ManualOwner
from test_drive_generations import bridge_for


@contextmanager
def boundary(tmp_path):
    bridge = bridge_for(Mock())
    authority = object()
    gate = DriveGenerations(bridge, authority)
    producer, consumer = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    gate.watch_peer(authority, consumer, tmp_path / 'hold')
    try:
        yield gate, bridge, authority, producer
    finally:
        producer.close()
        gate.stop_peer_watch()


def wait_closed(gate):
    deadline = time.monotonic() + 2.
    while not gate._boundary['closed'] and time.monotonic() < deadline:
        time.sleep(.005)
    with gate._bridge._epoch.lock, gate._bridge.sock_lock:
        assert gate._boundary['closed']


@pytest.mark.parametrize('phase', ['active', 'pending', 'closed'])
@pytest.mark.parametrize('failure', ['peer', 'expiry', 'connection'])
def test_independent_loss_retires_every_lifetime(tmp_path, phase, failure):
    with boundary(tmp_path) as (gate, bridge, authority, peer):
        parent = gate.open_parent(authority, 'navigate_to_pose', uuid4())
        owner = gate.reserve_child(authority, parent, uuid4())
        holder = receipt = None
        if phase != 'pending':
            holder = gate.begin(authority, owner, 'old', parent=parent, accepted_child=owner.child)
            assert holder is not None
        if phase == 'closed':
            receipt = gate.close(authority, holder, owner)
            assert receipt is not None
        pending = gate.reserve_child(authority, parent, uuid4())
        if failure == 'peer':
            peer.close()
        elif failure == 'expiry':
            # Portable clock fault; native wire fixture also waits the full 60 seconds.
            with bridge._epoch.lock, bridge.sock_lock:
                gate._boundary['deadline'] = time.monotonic() - 1.
        else:
            bridge.sock = Mock()
            bridge._session_generation += 1
        wait_closed(gate)
        assert gate._boundary['local_zero_written'] == (failure != 'connection')
        assert gate._pending == {} and gate._active is None and gate._parent is None
        assert not gate.allows_locked(holder)
        assert gate.begin(authority, pending, 'late', parent=parent, accepted_child=pending.child) is None
        assert gate.admit(authority, receipt, ManualOwner('web'), 'manual') is None
        assert gate.open_parent(authority, 'navigate_to_pose', uuid4(), receipt=receipt) is None
        # Stale acknowledgment does not consume the exact parent's one-shot receipt.
        assert gate.retire_parent(authority, object()) is None
        assert (gate.retire_parent(authority, parent) is not None) == (failure != 'connection')
        assert gate.retire_parent(authority, parent) is None
        assert bridge.sock.sendall.call_count == (0 if failure == 'connection' else
                                                 2 if phase == 'closed' else 1)


def test_typed_goal_correlated_budget_cannot_be_renewed(tmp_path):
    with boundary(tmp_path) as (gate, bridge, authority, peer):
        parent = gate.open_parent(authority, 'navigate_through_poses', uuid4())
        owner = gate.reserve_child(authority, parent, uuid4(), action='follow_path')
        result = SimpleNamespace(error_code=105, FAILED_TO_MAKE_PROGRESS=105)
        assert not gate.progress_failed(authority, parent, owner, owner.child, result)
        holder = gate.begin(authority, owner, 'follow', parent=parent, accepted_child=owner.child)
        assert holder is not None
        for caller, p, child in ((object(), parent, owner.child),
                                  (authority, object(), owner.child), (authority, parent, uuid4())):
            assert not gate.progress_failed(caller, p, owner, child, result)
        result.error_code = 100
        assert not gate.progress_failed(authority, parent, owner, owner.child, result)
        result.error_code = 105
        before = time.monotonic()
        assert gate.progress_failed(authority, parent, owner, owner.child, result)
        deadline = gate._boundary['deadline']
        assert before + 60. <= deadline <= time.monotonic() + 60.
        assert gate.progress_failed(authority, parent, owner, owner.child, result)
        assert gate._boundary['deadline'] == deadline
        receipt = gate.retire_parent(authority, parent)
        fresh = gate.open_parent(authority, 'navigate_to_pose', uuid4(), receipt=receipt)
        assert fresh is not None and gate._boundary['deadline'] is None
        assert not gate.progress_failed(authority, parent, owner, owner.child, result)


def test_restart_marker_blocks_even_fresh_authority_and_socket(tmp_path):
    with boundary(tmp_path) as (gate, bridge, authority, peer):
        parent = gate.open_parent(authority, 'navigate_to_pose', uuid4())
        receipt = gate.retire_parent(authority, parent)
    with boundary(tmp_path) as (gate, bridge, authority, peer):
        assert gate._boundary['reason'] == 'restart'
        assert gate.open_parent(authority, 'navigate_to_pose', uuid4()) is None
        assert gate.open_parent(authority, 'navigate_to_pose', uuid4(), receipt=receipt) is None
        assert gate.admit(authority, receipt, ManualOwner('physical'), 'fresh') is None
        bridge.sock.sendall.assert_not_called()


def test_marker_error_keeps_admission_closed(tmp_path):
    bridge = bridge_for(Mock())
    authority = object()
    gate = DriveGenerations(bridge, authority)
    producer, consumer = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    try:
        with pytest.raises(FileNotFoundError):
            gate.watch_peer(authority, consumer, tmp_path / 'missing' / 'hold')
        assert gate.open_parent(authority, 'navigate_to_pose', uuid4()) is None
        assert gate._boundary['reason'] == 'startup_unknown'
    finally:
        producer.close()
        gate.stop_peer_watch()


@pytest.mark.parametrize('failure', ['descriptor', 'disconnect', 'replacement', 'expiry'])
def test_writer_check_closes_before_watchdog_poll(tmp_path, failure):
    with boundary(tmp_path) as (gate, bridge, authority, peer):
        parent = gate.open_parent(authority, 'navigate_to_pose', uuid4())
        owner = gate.reserve_child(authority, parent, uuid4())
        holder = gate.begin(authority, owner, 'old', parent=parent, accepted_child=owner.child)
        # Hold the writer locks so the watchdog cannot win the race for this check.
        with bridge._epoch.lock, bridge.sock_lock:
            if failure == 'descriptor':
                gate._peer.close()
            elif failure == 'disconnect':
                bridge._link_connected = False
            elif failure == 'replacement':
                bridge.sock = Mock()
                bridge._session_generation += 1
            else:
                gate._boundary['deadline'] = time.monotonic() - 1.
            assert not gate.allows_locked(holder)
            assert gate._boundary['closed'] and gate._active is None
            assert gate._boundary['reason'] == (
                'peer_loss' if failure == 'descriptor' else
                'expiry' if failure == 'expiry' else 'connection_loss')


def test_closed_boundary_receipt_is_invalid_after_socket_replacement(tmp_path):
    with boundary(tmp_path) as (gate, bridge, authority, peer):
        parent = gate.open_parent(authority, 'navigate_to_pose', uuid4())
        peer.close()
        wait_closed(gate)
        assert gate._boundary['local_zero_written']
        bridge.sock = Mock()
        bridge._session_generation += 1
        assert gate.retire_parent(authority, parent) is None
        assert gate._boundary['receipt'] is None
        assert gate.retire_parent(authority, parent) is None
        assert gate.open_parent(authority, 'navigate_to_pose', uuid4()) is None


def test_unknown_write_invalidates_an_unclaimed_watchdog_receipt(tmp_path):
    with boundary(tmp_path) as (gate, bridge, authority, peer):
        parent = gate.open_parent(authority, 'navigate_to_pose', uuid4())
        peer.close()
        wait_closed(gate)
        assert gate.peer_status(authority)['local_zero_written']
        with bridge._epoch.lock, bridge.sock_lock:
            gate.write_failed_locked(bridge.sock)
        assert gate.retire_parent(authority, parent) is None
        assert gate.open_parent(authority, 'navigate_to_pose', uuid4()) is None
        bridge.sock.sendall.assert_called_once_with(b'DRIVE:0.0:0.0\n')


def test_shutdown_closes_and_joins_watchdog(tmp_path):
    with boundary(tmp_path) as (gate, bridge, authority, peer):
        parent = gate.open_parent(authority, 'navigate_to_pose', uuid4())
        owner = gate.reserve_child(authority, parent, uuid4())
        holder = gate.begin(authority, owner, 'old', parent=parent, accepted_child=owner.child)
        gate.stop_peer_watch()
        assert gate._boundary['reason'] == 'shutdown'
        assert gate._boundary['local_zero_written']
        assert not gate._peer_thread.is_alive() and gate._peer.fileno() == -1
        assert not gate.allows_locked(holder)
        assert gate.reserve_child(authority, parent, uuid4()) is None
        gate.stop_peer_watch()
        bridge.sock.sendall.assert_called_once_with(b'DRIVE:0.0:0.0\n')
