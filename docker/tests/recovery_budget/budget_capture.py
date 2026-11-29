"""Acceptance for offline BT expiry with loopback action servers."""


def validate_budget(capture):
    assert capture['elapsed_s'] <= 120., 'original case budget exceeded'
    assert capture['navigator_exit_code'] == 0, 'navigator teardown did not exit cleanly'
    thawed = capture['mode'] == 'budget-thaw'
    if thawed:
        assert capture['status'] == 4 and capture['result_error_code'] == 0, 'thawed goal did not succeed'
    else:
        assert capture['status'] == 6 and capture['result_error_code'] == 910, 'missing budget-specific abort'
    assert capture['recovery_actions'] == ['backup'], 'unexpected recovery dispatch'

    events = capture['motion_events_before_shutdown']
    assert events == capture['motion_events'], 'child activity appeared after terminal observation'
    expected = [('follow', 'accepted'), ('follow', 'progress_failed')] * 2
    expected += [('backup', 'accepted')]
    if capture['mode'] != 'budget-backup':
        expected += [('backup', 'succeeded'), ('follow', 'accepted')]
    if thawed:
        expected += [('follow', 'succeeded')]
    else:
        held_kind = 'follow' if capture['mode'] == 'budget-follow' else 'backup'
        expected += [(held_kind, 'cancel_requested'), (held_kind, 'canceled')]
    assert [(event['kind'], event['event']) for event in events] == expected, 'unexpected child lifecycle'

    active = set()
    seen = set()
    for event in events:
        child = event['child_id']
        if event['event'] == 'accepted':
            assert child not in seen, 'child UUID was reused'
            active.add(child)
            seen.add(child)
        elif event['event'] == 'cancel_requested':
            assert child in active and child == events[-1]['child_id'], 'wrong child canceled'
        else:
            assert child in active, 'child result has no matching acceptance'
            active.remove(child)
    assert not active, 'child goal still active'
    assert events[-1]['elapsed_s'] <= capture['result_elapsed_s'], 'child result arrived after navigator result'
    duration = capture['result_elapsed_s'] - events[1]['elapsed_s']
    assert 60. <= duration <= 65., 'terminal result did not arrive in the expected budget window'
