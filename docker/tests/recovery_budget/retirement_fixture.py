"""A synthetic output owner that can deny old commands after retirement."""

import threading
import time

from .budget_capture import validate_children


class SyntheticMotionFence:
    def __init__(self):
        self._lock = threading.Lock()
        self._closed_at = None
        self._output = 0.
        self._nonzero_writes = 0
        self._writes_at_retire = None
        self._rejected_writes = set()

    def allows_new_child(self):
        with self._lock:
            return self._closed_at is None

    def write(self, child, velocity):
        with self._lock:
            if self._closed_at is not None:
                self._rejected_writes.add(child)
                return False
            self._output = velocity
            self._nonzero_writes += velocity != 0.
            return True

    def retire(self):
        with self._lock:
            if self._closed_at is None:
                self._closed_at = time.monotonic()
                self._output = 0.
                self._writes_at_retire = self._nonzero_writes

    def snapshot(self):
        with self._lock:
            return dict(closed_at=self._closed_at, output=self._output,
                nonzero_writes=self._nonzero_writes, writes_at_retire=self._writes_at_retire,
                rejected_children=sorted(self._rejected_writes))


def validate_retirement(capture):
    assert capture['elapsed_s'] <= 120., 'original case budget exceeded'
    assert capture['navigator_exit_code'] == 0, 'navigator shutdown failed'
    assert capture['status'] == 6 and capture['result_error_code'] == 910, 'budget abort missing'
    assert capture['retirement_parents'] == [capture['goal_id'], capture['second_goal_id']], (
        'retirement did not match the actual navigator parents')
    assert len(capture['retirement_ack_at']) == 2, 'missing matching private acknowledgments'
    assert capture['retirement_ack_at'][0] <= capture['result_at'], 'invalid reply released first parent'
    assert capture['retirement_ack_at'][1] <= capture['second_result_at'], 'old reply released next parent'
    boundary = capture['output_fence']
    assert boundary['closed_at'] <= capture['fence_response_at'] <= capture['result_at'], (
        'navigator aborted before the output fence acknowledgment')
    assert boundary['output'] == 0. and boundary['nonzero_writes'], 'test did not stop an active output'
    assert boundary['nonzero_writes'] == boundary['writes_at_retire'], 'nonzero output after retirement'
    assert capture['second_status'] == 6 and capture['second_error_code'] == 910, 'fence lost on new goal'
    assert capture['second_goal_id'] != capture['goal_id'], 'replacement UUID was not tested'
    assert capture['accepted_before_second_goal'] == capture['accepted_after_second_goal'], 'new child admitted'
    assert capture['requests_before_second_goal'] == capture['requests_after_second_goal'], 'new child dispatched'
    assert capture['direct_follow_refused'], 'direct FollowPath bypassed the synthetic fence'
    assert capture['requests_after_direct'] == capture['requests_before_second_goal'] + 1, (
        'unexpected dispatch after the replacement result')
    assert capture['unsafe_child_id'] in boundary['rejected_children'], 'old output was not challenged'

    events = capture['motion_events_before_shutdown']
    unsafe = capture['unsafe_child_id']
    expected = [('follow', 'accepted'), ('follow', 'progress_failed')] * 2
    post_observation = capture['motion_events'][len(events):]
    assert capture['motion_events'][:len(events)] == events, 'inconsistent child timeline'
    if capture['mode'] == 'budget-reject-cancel':
        expected += [('backup', 'accepted'), ('backup', 'cancel_requested')]
        validate_children(events, expected, remaining=(unsafe,))
        assert events[-1]['child_id'] == unsafe, 'unexpected child rejected cancellation'
        assert capture['child_active_before_cleanup'], 'rejected child already retired in the fixture'
        assert len(post_observation) == 1, 'unexpected teardown activity'
        cleanup = post_observation[0]
        assert cleanup['child_id'] == unsafe and cleanup['event'] == 'fixture_cleanup', 'unexpected teardown activity'
    else:
        expected += [('follow', 'accepted'), ('follow', 'cancel_requested'), ('follow', 'canceled'),
            ('backup', 'accepted'), ('backup', 'output_rejected')]
        validate_children(events, expected)
        assert capture['late_request_before_fence'], 'late goal was not submitted before the fence'
        assert events[-1]['child_id'] == unsafe, 'unexpected late child'
        assert events[-3]['elapsed_s'] + capture['case_started_at'] <= capture['result_at'], (
            'held FollowPath was not canceled before the budget result')
        assert events[-2]['elapsed_s'] + capture['case_started_at'] > capture['result_at'], 'child was not accepted late'
        assert not post_observation, 'late activity during teardown'
    first_failure = capture['case_started_at'] + events[1]['elapsed_s']
    assert 60. <= boundary['closed_at'] - first_failure <= 65., 'fence closed outside the budget window'
