from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).parent))
from recovery_budget.retirement_fixture import SyntheticMotionFence, validate_retirement


def test_synthetic_owner_rejects_old_and_new_commands_after_retirement():
    fence = SyntheticMotionFence()

    assert fence.allows_new_child()
    assert fence.write('old', -.05)
    assert fence.snapshot()['output'] == -.05

    fence.retire()
    closed_at = fence.snapshot()['closed_at']
    assert not fence.allows_new_child()
    assert not fence.write('old', -.05)
    assert not fence.write('late', .22)
    fence.retire()
    assert fence.snapshot() == dict(closed_at=closed_at, output=0.,
        nonzero_writes=1, writes_at_retire=1, rejected_children=['late', 'old'])


def test_late_acceptance_requires_budget_order_and_complete_child_retirement():
    events = [dict(kind=kind, event=event, child_id=child, elapsed_s=when)
        for kind, event, child, when in [
            ('follow', 'accepted', 'a', 1.),
            ('follow', 'progress_failed', 'a', 1.01),
            ('follow', 'accepted', 'b', 1.1),
            ('follow', 'progress_failed', 'b', 1.11),
            ('follow', 'accepted', 'c', 1.2),
            ('follow', 'cancel_requested', 'c', 61.17),
            ('follow', 'canceled', 'c', 61.18),
            ('backup', 'accepted', 'd', 61.7),
            ('backup', 'output_rejected', 'd', 61.71),
        ]]
    fence = dict(closed_at=161.02, output=0., nonzero_writes=5, writes_at_retire=5,
        rejected_children=['d'])
    capture = dict(mode='budget-late-ack', elapsed_s=62.5, navigator_exit_code=0,
        status=6, result_error_code=910, second_status=6, second_error_code=910,
        case_started_at=100., result_at=161.19, fence_response_at=161.17, output_fence=fence,
        goal_id='first', second_goal_id='next', retirement_parents=['first', 'next'],
        retirement_ack_at=[161.17, 162.], second_result_at=162.1, accepted_before_second_goal=4,
        accepted_after_second_goal=4, requests_before_second_goal=4, requests_after_second_goal=4,
        direct_follow_refused=True, requests_after_direct=5,
        late_request_before_fence=True, unsafe_child_id='d',
        motion_events=events, motion_events_before_shutdown=events)
    validate_retirement(capture)
    for replacement in [
        dict(retirement_parents=['old', 'next']),
        dict(retirement_ack_at=[161.20, 162.]),
        dict(retirement_ack_at=[161.17, 162.2]),
        dict(output_fence=dict(fence, closed_at=101.)),
        dict(output_fence=dict(fence, closed_at=166.1), fence_response_at=166.2, result_at=166.3),
        dict(requests_after_second_goal=5),
        dict(output_fence=dict(fence, nonzero_writes=6)),
        dict(fence_response_at=161.20),
    ]:
        with pytest.raises(AssertionError):
            validate_retirement(dict(capture, **replacement))
    for changed in [events[:6] + events[7:],
                    events + [dict(events[-2], kind='spin', child_id='e')]]:
        with pytest.raises(AssertionError, match='unexpected child lifecycle'):
            validate_retirement(dict(capture, motion_events=changed, motion_events_before_shutdown=changed))
