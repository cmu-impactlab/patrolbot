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
    authority, owner = object(), NavigationOwner(uuid4(), uuid4())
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
    authority, owner = object(), NavigationOwner(uuid4(), uuid4())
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
