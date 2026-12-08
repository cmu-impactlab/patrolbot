import importlib.util
from pathlib import Path

import pytest


def test_expiry_requires_correlated_child_result_before_navigator_abort():
    probe = Path(__file__).parent / 'recovery_budget' / 'budget_capture.py'
    spec = importlib.util.spec_from_file_location('budget_capture', probe)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    motion = [
        dict(kind=kind, event=event, child_id=child, elapsed_s=elapsed)
        for kind, event, child, elapsed in [
            ('follow', 'accepted', 'a', 1.),
            ('follow', 'progress_failed', 'a', 1.1),
            ('follow', 'accepted', 'b', 1.3),
            ('follow', 'progress_failed', 'b', 1.4),
            ('backup', 'accepted', 'c', 1.5),
            ('backup', 'cancel_requested', 'c', 61.12),
            ('backup', 'canceled', 'c', 61.13),
        ]
    ]
    capture = dict(mode='budget-backup', elapsed_s=62., navigator_exit_code=0,
        status=6, result_error_code=910, recovery_actions=['backup'], result_elapsed_s=61.15,
        motion_events=motion, motion_events_before_shutdown=motion)
    module.validate_budget(capture)
    for replacement in [
        dict(result_error_code=0),
        dict(result_elapsed_s=61.125),
        dict(motion_events=motion + [dict(motion[-1], event='accepted', child_id='d')]),
    ]:
        with pytest.raises(AssertionError):
            module.validate_budget(dict(capture, **replacement))
    unrelated = motion[:-1] + [dict(motion[-1], child_id='d')]
    with pytest.raises(AssertionError, match='wrong child canceled'):
        module.validate_budget(dict(capture, motion_events=unrelated, motion_events_before_shutdown=unrelated))
