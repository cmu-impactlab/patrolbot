"""Portable failure-path checks for the isolated connection generation."""
import socket
import threading
import time
from types import SimpleNamespace
from unittest.mock import Mock
from uuid import uuid4

import pytest

from patrolbot_bridge.drive_generations import DriveGenerations, ManualOwner, NavigationOwner


def bridge_for(peer):
    epoch = SimpleNamespace(lock=threading.RLock(), guard=SimpleNamespace(epoch=1),
                            recovery=SimpleNamespace(token=object()))
    return SimpleNamespace(sock=peer, sock_lock=threading.Lock(), _epoch=epoch,
                           _session_generation=3, _link_connected=True, _undock_active=False,
                           get_clock=lambda: SimpleNamespace(
                               now=lambda: SimpleNamespace(nanoseconds=time.time_ns())))


@pytest.mark.parametrize('phase', ['before_begin', 'writing', 'retiring'])
def test_unknown_delivery_invalidates_grant_and_shuts_down_socket(phase):
    peer = Mock()
    bridge = bridge_for(peer)
    authority, owner = object(), NavigationOwner(None, uuid4())
    gate = DriveGenerations(bridge, authority)
    binding = None
    if phase != 'before_begin':
        binding = gate.begin(authority, owner, 'old')
        assert binding is not None
    if phase == 'retiring':
        peer.sendall.side_effect = OSError('delivery unknown')
        assert gate.close(authority, binding, owner) is None
        peer.sendall.assert_called_once_with(b'DRIVE:0.0:0.0\n')
    else:
        with bridge._epoch.lock, bridge.sock_lock:
            gate.write_failed_locked(peer)
    peer.shutdown.assert_called_once_with(socket.SHUT_RDWR)
    assert gate.begin(authority, owner, 'fresh') is None
    assert gate.admit(authority, None, ManualOwner('web'), 'fresh') is None
    assert gate.close(authority, binding, owner) is None
    with bridge._epoch.lock, bridge.sock_lock:
        assert not gate.allows_locked(binding)


def test_partly_delivered_zero_ends_stream_without_a_receipt():
    class PartialWriter:
        def sendall(self, command):
            writer.sendall(command[:8])
            raise OSError('short write followed by connection failure')

        def shutdown(self, how):
            writer.shutdown(how)

    writer, peer = socket.socketpair()
    with writer, peer:
        peer.settimeout(1.)
        bridge = bridge_for(PartialWriter())
        authority, owner = object(), NavigationOwner(None, uuid4())
        gate = DriveGenerations(bridge, authority)
        binding = gate.begin(authority, owner, 'old')
        assert binding is not None
        assert gate.close(authority, binding, owner) is None
        assert gate.admit(authority, None, ManualOwner('web'), 'fresh') is None
        with peer.makefile('rb') as stream:
            assert stream.readline() == b'DRIVE:0.'
            assert stream.read() == b''


def test_lost_receipt_cannot_be_reissued_or_reused_after_restart():
    peer = Mock()
    bridge = bridge_for(peer)
    authority, owner = object(), NavigationOwner(None, uuid4())
    gate = DriveGenerations(bridge, authority)
    assert gate.begin(object(), owner, 'old') is None
    binding = gate.begin(authority, owner, 'old')
    receipt = gate.close(authority, binding, owner)
    assert receipt is not None
    fresh = ManualOwner('physical')
    assert gate.admit(authority, None, fresh, 'new') is None
    assert gate.close(authority, binding, owner) is None
    peer.sendall.assert_called_once_with(b'DRIVE:0.0:0.0\n')

    replacement = bridge_for(Mock())
    restart = DriveGenerations(replacement, object())
    assert restart.admit(authority, receipt, fresh, 'new') is None
    assert restart.begin(authority, owner, 'old') is None
    with replacement._epoch.lock, replacement.sock_lock:
        assert not restart.allows_locked(binding)


@pytest.mark.parametrize('action', ['navigate_to_pose', 'navigate_through_poses'])
def test_reserved_children_share_only_the_original_live_parent(action):
    peer = Mock()
    bridge = bridge_for(peer)
    authority = object()
    gate = DriveGenerations(bridge, authority)
    parent = gate.open_parent(authority, action, uuid4())
    assert parent is not None
    assert gate.open_parent(authority, action, parent.goal) is None
    first = gate.reserve_child(authority, parent, uuid4())
    assert first is not None
    # Neither UUID knowledge, a different response UUID, nor a foreign capability admits.
    forged = NavigationOwner(parent.goal, first.child)
    assert gate.begin(authority, forged, 'first', parent=parent, accepted_child=first.child) is None
    assert gate.begin(authority, first, 'first', parent=parent, accepted_child=uuid4()) is None
    assert gate.begin(authority, first, 'first', parent=object(), accepted_child=first.child) is None
    assert gate.begin(authority, first, 'first') is None
    holder = gate.begin(authority, first, 'first', parent=parent, accepted_child=first.child)
    assert holder is not None
    # C1 terminal closure leaves P live; C2 was reserved before its send.
    second = gate.reserve_child(authority, parent, uuid4())
    receipt = gate.close(authority, holder, first)
    assert receipt is not None
    assert gate.reserve_child(authority, parent, first.child) is None
    assert gate.admit(authority, receipt, first, 'replay',
                      parent=parent, accepted_child=first.child) is None
    next_holder = gate.admit(authority, receipt, second, 'second',
                             parent=parent, accepted_child=second.child)
    assert next_holder is not None
    pending = gate.reserve_child(authority, parent, uuid4())
    assert pending is not None
    assert gate.retire_parent(object(), parent) is None
    replacement_receipt = gate.retire_parent(authority, parent)
    assert replacement_receipt is not None
    assert not gate.allows_locked(next_holder)
    assert gate.open_parent(authority, action, parent.goal, receipt=replacement_receipt) is None
    assert gate.reserve_child(authority, parent, uuid4()) is None
    assert gate.open_parent(authority, action, uuid4()) is None
    replacement = gate.open_parent(authority, action, uuid4(), receipt=replacement_receipt)
    child = gate.reserve_child(authority, replacement, uuid4())
    # A late acknowledgement cannot consume Q's still-valid receipt.
    assert gate.admit(authority, replacement_receipt, pending, 'late',
                      parent=parent, accepted_child=pending.child) is None
    assert gate.admit(authority, replacement_receipt, pending, 'late',
                      parent=parent, accepted_child=uuid4()) is None
    fresh = gate.admit(authority, replacement_receipt, child, 'fresh',
                        parent=replacement, accepted_child=child.child)
    assert fresh is not None
    assert gate.retire_parent(authority, parent) is None
    assert gate.close(authority, next_holder, second) is None
    assert gate.allows_locked(fresh)
    assert peer.sendall.call_count == 2


@pytest.mark.parametrize('failure', ['pending', 'lost_receipt', 'socket', 'write'])
def test_retirement_closes_pending_dispatch_even_without_an_accepted_holder(failure):
    bridge = bridge_for(Mock())
    authority = object()
    gate = DriveGenerations(bridge, authority)
    parent = gate.open_parent(authority, 'navigate_to_pose', uuid4())
    pending = gate.reserve_child(authority, parent, uuid4())
    child_receipt = None
    if failure == 'lost_receipt':
        holder = gate.begin(authority, pending, 'old', parent=parent, accepted_child=pending.child)
        child_receipt = gate.close(authority, holder, pending)
        assert child_receipt is not None
        pending = gate.reserve_child(authority, parent, uuid4())
    elif failure == 'socket':
        bridge.sock = Mock()
        bridge._session_generation += 1
        assert gate.begin(authority, ManualOwner('physical'), 'cross_socket') is None
        assert gate.begin(authority, pending, 'cross_socket',
                          parent=parent, accepted_child=pending.child) is None
    elif failure == 'write':
        bridge.sock.sendall.side_effect = OSError('lost zero')
    receipt = gate.retire_parent(authority, parent)
    assert (receipt is not None) == (failure == 'pending')
    assert gate.retire_parent(authority, parent) is None
    assert gate.begin(authority, pending, 'late', parent=parent, accepted_child=pending.child) is None
    assert gate.begin(authority, ManualOwner('web'), 'manual') is None
    assert gate.admit(authority, None, ManualOwner('web'), 'manual') is None
    assert gate.admit(authority, child_receipt, ManualOwner('web'), 'manual') is None
    assert gate.open_parent(authority, 'navigate_to_pose', uuid4()) is None
    if failure != 'pending':
        assert gate.open_parent(authority, 'navigate_to_pose', uuid4(),
                                receipt=child_receipt) is None
    assert gate.reserve_child(authority, parent, uuid4()) is None
    assert gate._active is None


def test_late_parent_retirement_cannot_zero_a_manual_replacement():
    bridge = bridge_for(Mock())
    authority = object()
    gate = DriveGenerations(bridge, authority)
    parent = gate.open_parent(authority, 'navigate_to_pose', uuid4())
    pending = gate.reserve_child(authority, parent, uuid4())
    assert gate.begin(authority, ManualOwner('physical'), 'manual') is None
    assert gate.begin(authority, NavigationOwner(None, uuid4()), 'direct') is None
    receipt = gate.retire_parent(authority, parent)
    assert receipt is not None
    manual = gate.admit(authority, receipt, ManualOwner('physical'), 'manual')
    assert manual is not None
    assert gate.open_parent(authority, 'navigate_to_pose', uuid4()) is None
    assert gate.retire_parent(authority, parent) is None
    assert gate.allows_locked(manual)
    assert gate.reserve_child(authority, parent, uuid4()) is None
    assert gate.begin(authority, pending, 'late', parent=parent, accepted_child=pending.child) is None
    bridge.sock.sendall.assert_called_once_with(b'DRIVE:0.0:0.0\n')


def test_retire_between_children_requires_the_exact_child_receipt():
    bridge = bridge_for(Mock())
    authority = object()
    gate = DriveGenerations(bridge, authority)
    parent = gate.open_parent(authority, 'navigate_to_pose', uuid4())
    child = gate.reserve_child(authority, parent, uuid4())
    holder = gate.begin(authority, child, 'first', parent=parent, accepted_child=child.child)
    child_receipt = gate.close(authority, holder, child)
    assert child_receipt is not None
    manual = ManualOwner('web')
    assert gate.admit(authority, child_receipt, manual, 'manual') is None
    parent_receipt = gate.retire_parent(authority, parent, child_receipt=child_receipt)
    assert parent_receipt is not None and parent_receipt is not child_receipt
    assert gate.admit(authority, child_receipt, manual, 'manual') is None
    assert gate.admit(authority, parent_receipt, manual, 'manual') is not None
    assert bridge.sock.sendall.call_count == 2


def test_late_acknowledgement_cannot_spend_replacement_receipt():
    bridge = bridge_for(Mock())
    authority = object()
    gate = DriveGenerations(bridge, authority)
    parent = gate.open_parent(authority, 'navigate_to_pose', uuid4())
    pending = gate.reserve_child(authority, parent, uuid4())
    receipt = gate.retire_parent(authority, parent)
    replacement = gate.open_parent(authority, 'navigate_to_pose', uuid4(), receipt=receipt)
    child = gate.reserve_child(authority, replacement, uuid4())
    assert receipt is not None
    # Exercise the old response while the receipt is valid, before Q takes the writer.
    assert gate.admit(authority, receipt, pending, 'late',
                      parent=parent, accepted_child=pending.child) is None
    assert gate.admit(authority, receipt, child, 'fresh',
                      parent=replacement, accepted_child=child.child) is not None
