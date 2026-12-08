"""In-process generation binding for isolated bridge writer experiments."""

import socket


class DriveGenerations:
    """Close or admit a private holder on one continuous hardware connection.

    A close receipt means the local zero write completed. It is not a peer
    acknowledgment or proof of a physical stop. Reconnecting invalidates the
    entire instance; new transport-time admission is deliberately undefined.
    """

    def __init__(self, bridge):
        self._bridge = bridge
        self._active = None
        self._receipt = None
        self._socket = None
        self._session = None
        self._delivery_unknown = False

    def begin(self):
        bridge = self._bridge
        with bridge._epoch.lock, bridge.sock_lock:
            if (self._delivery_unknown or self._socket is not None or bridge.sock is None
                    or not bridge._link_connected or bridge._undock_active):
                return None
            self._socket = bridge.sock
            self._session = bridge._session_generation
            self._active = object()
            return self._active

    def admit(self, receipt):
        bridge = self._bridge
        with bridge._epoch.lock, bridge.sock_lock:
            if (receipt is None or receipt is not self._receipt
                    or not self._matches_connection_locked() or bridge._undock_active):
                return None
            self._receipt = None
            self._active = object()
            return self._active

    def close(self, holder):
        bridge = self._bridge
        with bridge._epoch.lock, bridge.sock_lock:
            if holder is None or holder is not self._active:
                return None
            self._active = None
            if not self._matches_connection_locked() or bridge._undock_active:
                return None
            try:
                self._socket.sendall(b'DRIVE:0.0:0.0\n')
            except OSError:
                self.write_failed_locked(self._socket)
                return None
            self._receipt = object()
            return self._receipt

    def allows_locked(self, holder):
        """Must hold both writer locks from this check through the actual write."""
        return (holder is not None and holder is self._active
                and self._matches_connection_locked())

    def write_failed_locked(self, failed_socket):
        """Retire delivery-unknown work without reusing a partial TCP line."""
        self._active = None
        self._receipt = None
        self._delivery_unknown = True
        if self._bridge.sock is failed_socket:
            try:
                failed_socket.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass

    def _matches_connection_locked(self):
        bridge = self._bridge
        return (self._socket is not None and bridge.sock is self._socket
                and bridge._session_generation == self._session)
