"""Portable failure-path checks for the isolated connection generation."""
import socket
import threading
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from patrolbot_bridge.drive_generations import DriveGenerations


@pytest.mark.parametrize('phase', ['before_begin', 'writing', 'retiring'])
def test_unknown_delivery_invalidates_grant_and_shuts_down_socket(phase):
    peer = Mock()
    bridge = SimpleNamespace(sock=peer, sock_lock=threading.Lock(),
                             _epoch=SimpleNamespace(lock=threading.RLock()),
                             _session_generation=3, _link_connected=True,
                             _undock_active=False)
    gate = DriveGenerations(bridge)
    owner = None
    if phase != 'before_begin':
        owner = gate.begin()
        assert owner is not None
    if phase == 'retiring':
        peer.sendall.side_effect = OSError('delivery unknown')
        assert gate.close(owner) is None
        peer.sendall.assert_called_once_with(b'DRIVE:0.0:0.0\n')
    else:
        with bridge._epoch.lock, bridge.sock_lock:
            gate.write_failed_locked(peer)
    peer.shutdown.assert_called_once_with(socket.SHUT_RDWR)
    assert gate.begin() is None
    assert gate.admit(None) is None
    assert gate.close(owner) is None
    with bridge._epoch.lock, bridge.sock_lock:
        assert not gate.allows_locked(owner)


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
        bridge = SimpleNamespace(sock=PartialWriter(), sock_lock=threading.Lock(),
                                 _epoch=SimpleNamespace(lock=threading.RLock()),
                                 _session_generation=3, _link_connected=True,
                                 _undock_active=False)
        gate = DriveGenerations(bridge)
        owner = gate.begin()
        assert owner is not None
        assert gate.close(owner) is None
        assert gate.admit(None) is None
        with peer.makefile('rb') as stream:
            assert stream.readline() == b'DRIVE:0.'
            assert stream.read() == b''
