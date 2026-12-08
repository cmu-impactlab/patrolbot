"""In-process generation binding for isolated bridge writer experiments."""

import os
import select
import socket
import threading
import time
from dataclasses import dataclass
from uuid import UUID

from patrolbot_bridge.manual_active import MANUAL_ACTIVE_TIMEOUT


@dataclass(frozen=True, eq=False)
class NavigationParent:
    """Opaque live outer admission; UUID knowledge is not this capability."""

    action: str
    goal: UUID

    def __post_init__(self):
        if (self.action not in ('navigate_to_pose', 'navigate_through_poses')
                or not isinstance(self.goal, UUID) or not self.goal.int):
            raise ValueError('invalid navigation parent')


@dataclass(frozen=True, eq=False)
class NavigationOwner:
    """One-shot child dispatch, or a direct accepted action when parent is None."""

    parent: UUID | None
    child: UUID
    action: str | None = None

    def __post_init__(self):
        if (self.action not in (None, 'follow_path', 'backup', 'spin', 'wait')
                or not isinstance(self.child, UUID) or not self.child.int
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
        self._parent = None
        self._parent_connection = None
        self._pending = {}
        self._boundary = None

    def watch_peer(self, authority, peer, marker):
        """Fixture-only, before admission: crash-persistent hold, no release API.

        The private socket is a liveness capability, not a command channel.
        A fresh marker attests only to the fixture's new isolated pipeline.
        """
        bridge = self._bridge
        with bridge._epoch.lock, bridge.sock_lock:
            if (authority is not self._authority or self._boundary is not None
                    or self._parent is not None or self._socket is not None
                    or peer.family != socket.AF_UNIX or peer.type != socket.SOCK_SEQPACKET):
                raise ValueError('peer boundary requires fresh private fixture admission')
            self._boundary = dict(closed=True, reason='startup_unknown', deadline=None,
                                  parent=None, receipt=None, local_zero_written=False, closed_at=None)
            self._peer_stop = threading.Event()
            self._peer_thread = None
            self._peer = peer
            # Persist BEFORE permitting work. Existing markers survive process loss.
            try:
                fd = os.open(marker, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
            except FileExistsError:
                restart = True
            else:
                with os.fdopen(fd, 'wb') as stream:
                    stream.write(b'closed on restart; no automatic release\n')
                    stream.flush()
                    os.fsync(stream.fileno())
                directory = os.open(os.path.dirname(os.path.abspath(marker)), os.O_RDONLY)
                try:
                    os.fsync(directory)
                finally:
                    os.close(directory)
                restart = False
            self._boundary.update(closed=restart, reason='restart' if restart else None)
            self._peer_thread = threading.Thread(target=self._watch_peer, args=(peer,), daemon=True)
            self._peer_thread.start()

    def progress_failed(self, authority, parent, owner, result_child, result):
        """Trusted fixture supplies the exact admitted FollowPath and typed result."""
        bridge = self._bridge
        with bridge._epoch.lock, bridge.sock_lock:
            if (self._boundary is None or self._boundary_closed_locked()
                    or authority is not self._authority or parent is None or parent is not self._parent
                    or self._active is None or self._active.owner is not owner
                    or owner.action != 'follow_path'
                    or owner.parent != parent.goal or result_child != owner.child
                    or result.error_code != result.FAILED_TO_MAKE_PROGRESS):
                return False
            if self._boundary['deadline'] is None:
                self._boundary['deadline'] = time.monotonic() + 60.
            return True

    def _watch_peer(self, peer):
        try:
            while not self._peer_stop.wait(.02):
                bridge = self._bridge
                with bridge._epoch.lock, bridge.sock_lock:
                    self._boundary_closed_locked()
        finally:
            peer.close()

    def _trip_boundary_locked(self, reason):
        state = self._boundary
        state.update(closed=True, reason=reason, parent=self._parent, closed_at=time.monotonic())
        self._parent = None
        self._pending.clear()
        self._active = None
        if self._socket is None and self._parent_connection is not None:
            self._socket, self._session = self._parent_connection
        state['receipt'] = self._zero_locked()
        state['local_zero_written'] = state['receipt'] is not None
        self._receipt = None

    def stop_peer_watch(self):
        if self._boundary is not None:
            with self._bridge._epoch.lock, self._bridge.sock_lock:
                if not self._boundary['closed']:
                    self._trip_boundary_locked('shutdown')
            self._peer_stop.set()
            if self._peer_thread is not None:
                self._peer_thread.join(timeout=5.)
            else:
                self._peer.close()

    def peer_status(self, authority):
        """Observe completed closure under the writer locks; never disclose a receipt."""
        with self._bridge._epoch.lock, self._bridge.sock_lock:
            if authority is not self._authority or self._boundary is None:
                return None
            return {key: self._boundary[key] for key in (
                'closed', 'reason', 'closed_at', 'local_zero_written')}

    def _boundary_closed_locked(self):
        state = self._boundary
        if state is not None and not state['closed']:
            try:
                lost = bool(select.select([self._peer], [], [], 0)[0])
            except (OSError, ValueError):
                lost = True
            connection = self._parent_connection
            replaced = ((self._socket is not None and not self._matches_connection_locked())
                        or (connection is not None and (
                            connection != (self._bridge.sock, self._bridge._session_generation)
                            or not self._bridge._link_connected)))
            if lost or replaced:
                self._trip_boundary_locked('peer_loss' if lost else 'connection_loss')
            elif state['deadline'] is not None and time.monotonic() >= state['deadline']:
                self._trip_boundary_locked('expiry')
        return state is not None and state['closed']

    def open_parent(self, authority, action, goal, *, receipt=None):
        """Trusted outer admission, before any child dispatch (portable fixture only)."""
        bridge = self._bridge
        with bridge._epoch.lock, bridge.sock_lock:
            if (self._boundary_closed_locked() or authority is not self._authority or self._parent is not None
                    or self._active is not None or bridge._undock_active
                    or self._delivery_unknown or goal in self._used_goals
                    or bridge.sock is None or not bridge._link_connected
                    or receipt is not self._receipt
                    or (self._socket is not None and
                        (receipt is None or not self._matches_connection_locked()))):
                return None
            parent = NavigationParent(action, goal)
            self._used_goals.add(goal)
            self._parent = parent
            self._parent_connection = (bridge.sock, bridge._session_generation)
            if self._boundary is not None:
                self._boundary['deadline'] = None
            return parent

    def reserve_child(self, authority, parent, child, *, action=None):
        """Call before sending; retain this exact record across response timeouts."""
        bridge = self._bridge
        with bridge._epoch.lock, bridge.sock_lock:
            if (self._boundary_closed_locked() or authority is not self._authority or parent is None or parent is not self._parent
                    or self._delivery_unknown or child in self._used_goals
                    or self._parent_connection != (bridge.sock, bridge._session_generation)
                    or not bridge._link_connected or bridge.sock is None
                    or (self._socket is not None and not self._matches_connection_locked())):
                return None
            owner = NavigationOwner(parent.goal, child, action)
            self._used_goals.add(child)
            self._pending[owner] = parent
            return owner

    def retire_parent(self, authority, parent, *, child_receipt=None):
        """Invalidate pending/accepted children and finish local zero under writer locks."""
        bridge = self._bridge
        with bridge._epoch.lock, bridge.sock_lock:
            if self._boundary_closed_locked():
                state = self._boundary
                if authority is self._authority and parent is not None and parent is state['parent']:
                    receipt, state['receipt'] = state['receipt'], None
                    return receipt if self._matches_connection_locked() else None
                return None
            if authority is not self._authority or parent is None or parent is not self._parent:
                return None
            self._parent = None
            self._pending.clear()
            holder = self._active
            self._active = None
            # Even a parent retired before the first acknowledgement closes begin().
            if self._socket is None:
                self._socket, self._session = self._parent_connection
            elif holder is None and (child_receipt is None or child_receipt is not self._receipt):
                # A lost child-close receipt cannot be recovered by retiring its parent.
                self._receipt = None
                return None
            return self._zero_locked()

    def begin(self, authority, owner, namespace, *, parent=None, accepted_child=None):
        bridge = self._bridge
        with bridge._epoch.lock, bridge.sock_lock:
            if (self._boundary_closed_locked() or authority is not self._authority or self._delivery_unknown
                    or self._socket is not None or bridge.sock is None
                    or not bridge._link_connected or bridge._undock_active
                    or (self._parent_connection is not None and self._parent_connection != (
                        bridge.sock, bridge._session_generation))):
                return None
            binding = self._bind_locked(owner, namespace, parent, accepted_child)
            if binding is None:
                return None
            self._socket = bridge.sock
            self._session = bridge._session_generation
            return binding

    def admit(self, authority, receipt, owner, namespace, *, parent=None, accepted_child=None):
        bridge = self._bridge
        with bridge._epoch.lock, bridge.sock_lock:
            if (self._boundary_closed_locked() or authority is not self._authority or receipt is None or receipt is not self._receipt
                    or not self._matches_connection_locked() or bridge._undock_active):
                return None
            binding = self._bind_locked(owner, namespace, parent, accepted_child)
            if binding is not None:
                self._receipt = None
            return binding

    def _bind_locked(self, owner, namespace, parent, accepted_child):
        if (not isinstance(namespace, str) or not namespace.isascii()
                or not namespace.isidentifier() or namespace in self._used_namespaces):
            return None
        if self._parent is not None and (
            not isinstance(owner, NavigationOwner) or owner.parent != self._parent.goal
        ):
            return None
        if isinstance(owner, NavigationOwner):
            if owner.parent is not None:
                if (parent is None or parent is not self._parent
                        or self._pending.get(owner) is not parent
                        or self._parent_connection != (
                            self._bridge.sock, self._bridge._session_generation)
                        or accepted_child != owner.child):
                    return None
                del self._pending[owner]
            else:
                if parent is not None or owner.child in self._used_goals:
                    return None
                self._used_goals.add(owner.child)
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
            return self._zero_locked()

    def _zero_locked(self):
        self._receipt = None
        if (self._delivery_unknown or not self._matches_connection_locked()
                or self._bridge._undock_active):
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
        return (not self._boundary_closed_locked() and holder is not None and holder is self._active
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
        self._parent = None
        self._pending.clear()
        if self._boundary is not None:
            self._boundary['receipt'] = None
        if self._bridge.sock is failed_socket:
            try:
                failed_socket.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass

    def _matches_connection_locked(self):
        bridge = self._bridge
        return (bridge._link_connected and self._socket is not None and bridge.sock is self._socket
                and bridge._session_generation == self._session)
