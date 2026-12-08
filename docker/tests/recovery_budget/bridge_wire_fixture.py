"""Opt-in direct fixture admission, joining private BT retirement to the TCP writer."""
from .bridge_wire_client import BridgeWireClient
from .retirement_fixture import SyntheticMotionFence


class BridgeWireFence(SyntheticMotionFence):
    def __init__(self, log_path):
        super().__init__()
        self.client = BridgeWireClient(log_path)
        self.retirements = []

    def open_parent(self, action, goal):
        assert self.client.request('parent', action, goal)

    def write(self, child, velocity):
        with self._lock:
            accepted = self.client.request('write', child, velocity)
            if not accepted:
                self._rejected_writes.add(child)
                return False
            assert self._closed_at is None
            self._output = velocity
            self._nonzero_writes += velocity != 0.
            return True

    def retire_parent(self, goal):
        with self._lock:
            result = self.client.request('retire', goal)
            assert result['parent'] == goal
            self.retirements.append(result)
            if self._closed_at is None:
                self._closed_at = result['closed_at']
                self._output = 0.
                self._writes_at_retire = self._nonzero_writes

    def check(self):
        result = self.client.request('check')
        assert result['nonzero_after_zero'] == 0 and result['delayed_result'] == [False]
        return dict(result, retirements=self.retirements)
