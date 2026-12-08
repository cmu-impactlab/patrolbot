"""In-process generation binding for isolated bridge writer experiments."""

import socket
import time
from dataclasses import dataclass
from uuid import UUID

from patrolbot_bridge.manual_active import MANUAL_ACTIVE_TIMEOUT


@dataclass(frozen=True, eq=False)
class NavigationOwner:
    """An accepted child and its parent, captured by a trusted admission caller."""

    parent: UUID | None
    child: UUID

    def __post_init__(self):
        if (not isinstance(self.child, UUID) or not self.child.int
                or (self.parent is not None and
                    (not isinstance(self.parent, UUID) or not self.parent.int
                     or self.parent == self.child))):
            raise ValueError('invalid navigation owner')


@dataclass(frozen=True, eq=False)
class ManualOwner:
    """Physical and dashboard admission must supply their own evidence."""

    source: str

    def __post_init__(self):
        if self.source not in ('physical', 'web'):
            raise ValueError('invalid manual source')


@dataclass(frozen=True, eq=False)
class PipelineBinding:
    """The isolated final subscription captures this immutable binding."""

    namespace: str
    owner: NavigationOwner | ManualOwner
    origin: object
    localization: object
    admitted_at_ns: int


class DriveGenerations:
    """Close or admit a private holder on one continuous hardware connection.

    A close receipt means the local zero write completed. It is not a peer
    acknowledgment or proof of a physical stop. Reconnecting invalidates the
    entire instance; new transport-time admission is deliberately undefined.
    """

    def __init__(self, bridge, authority):
        self._bridge = bridge
        self._authority = authority
        self._active = None
        self._receipt = None
        self._socket = None
        self._session = None
        self._delivery_unknown = False
        self._used_namespaces = set()
        self._used_goals = set()
        self._manual_observation = None

    def begin(self, authority, owner, namespace):
        bridge = self._bridge
        with bridge._epoch.lock, bridge.sock_lock:
            if (authority is not self._authority or self._delivery_unknown
                    or self._socket is not None or bridge.sock is None
                    or not bridge._link_connected or bridge._undock_active):
                return None
            binding = self._bind_locked(owner, namespace)
            if binding is None:
                return None
            self._socket = bridge.sock
            self._session = bridge._session_generation
            return binding

    def admit(self, authority, receipt, owner, namespace):
        bridge = self._bridge
        with bridge._epoch.lock, bridge.sock_lock:
            if (authority is not self._authority or receipt is None or receipt is not self._receipt
                    or not self._matches_connection_locked() or bridge._undock_active):
                return None
            binding = self._bind_locked(owner, namespace)
            if binding is not None:
                self._receipt = None
            return binding

    def _bind_locked(self, owner, namespace):
        if (not isinstance(namespace, str) or not namespace.isascii()
                or not namespace.isidentifier() or namespace in self._used_namespaces):
            return None
        if isinstance(owner, NavigationOwner):
            goals = {owner.parent, owner.child} - {None}
            if goals & self._used_goals:
                return None
            self._used_goals.update(goals)
        elif not isinstance(owner, ManualOwner):
            return None
        self._used_namespaces.add(namespace)
        epoch = self._bridge._epoch
        self._manual_observation = None
        self._active = PipelineBinding(
            namespace, owner, epoch.guard.epoch, epoch.recovery.token,
            self._bridge.get_clock().now().nanoseconds)
        return self._active

    def close(self, authority, holder, owner):
        bridge = self._bridge
        with bridge._epoch.lock, bridge.sock_lock:
            if (authority is not self._authority or holder is None
                    or holder is not self._active or owner is not holder.owner):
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

    def permits_motion_locked(self, holder):
        # Navigation never borrows manual authorization from an unrelated
        # deadman. Manual is checked even if localization is already ready.
        bridge = self._bridge
        if (holder.origin != bridge._epoch.guard.epoch or bridge._undock_active
                or bridge._undock_turn.busy):
            return False
        if isinstance(holder.owner, NavigationOwner):
            return (holder.localization == bridge._epoch.recovery.token
                    and bridge._epoch.commands_allowed and bridge._lidar_ready())
        observation = self._manual_observation
        if observation is None:
            return False
        stamp, evidence = observation
        age = (bridge.get_clock().now().nanoseconds - stamp) / 1e9
        return 0. <= age <= MANUAL_ACTIVE_TIMEOUT and bridge._manual_drive_allowed(evidence)

    def observe_manual(self, source, active, info):
        bridge = self._bridge
        with bridge._epoch.lock:
            holder = self._active
            if (holder is None or not isinstance(holder.owner, ManualOwner)
                    or holder.owner.source != source):
                return
            stamp = (info.get('source_timestamp') if isinstance(info, dict)
                     else getattr(info, 'source_timestamp', None))
            if type(stamp) is not int or stamp <= holder.admitted_at_ns:
                return
            age = (bridge.get_clock().now().nanoseconds - stamp) / 1e9
            if not 0. <= age <= MANUAL_ACTIVE_TIMEOUT:
                return
            if self._manual_observation is not None and stamp <= self._manual_observation[0]:
                return
            self._manual_observation = (stamp, time.monotonic() if active else 0.)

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
        return (bridge._link_connected and self._socket is not None and bridge.sock is self._socket
                and bridge._session_generation == self._session)
