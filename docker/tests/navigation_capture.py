"""Assertions shared by isolated Nav2 integration and offline regression tests."""

import re


_RECOVERY_LOG_EVENTS = {
    ('controller_server', 'Failed to make progress'): 'progress_failure',
    ('controller_server', 'Received a goal, begin computing control effort.'): 'follow_path_start',
    ('local_costmap.local_costmap', 'Received request to clear entirely the local_costmap'): 'local_clear',
    ('global_costmap.global_costmap', 'Received request to clear entirely the global_costmap'): 'global_clear',
    ('behavior_server', 'Running backup'): 'backup_start',
    ('behavior_server', 'backup failed'): 'backup_failed',
    ('behavior_server', 'Running spin'): 'spin_start',
    ('behavior_server', 'spin failed'): 'spin_failed',
    ('behavior_server', 'Running wait'): 'wait_start',
    ('behavior_server', 'wait completed successfully'): 'wait_succeeded',
}
_STAMPED_LOG = re.compile(r'\[(\d+)\.(\d{1,9})\] \[([^]]+)\]:\s*(.*)')


def recovery_log_cutoff(goal_sent_ns, observed_ns, monotonic_elapsed_s, deadline_overrun_s):
    """Reject runs whose ROS log clock stepped relative to the test deadline."""
    ros_elapsed_s = (observed_ns - goal_sent_ns) / 1e9
    if abs(ros_elapsed_s - monotonic_elapsed_s) > .25:
        raise ValueError(
            f'ROS clock elapsed {ros_elapsed_s:.3f}s vs monotonic {monotonic_elapsed_s:.3f}s')
    return observed_ns - round(deadline_overrun_s * 1e9)


def progress_recovery_timeline(log, goal_sent_ns, observation_end_ns):
    """Summarize stamped events from the isolated goal, before teardown."""
    events = []
    for line in log.splitlines():
        fields = _STAMPED_LOG.search(line)
        if fields is None:
            continue
        seconds, fraction, node, message = fields.groups()
        event = _RECOVERY_LOG_EVENTS.get((node, message.strip()))
        if event is None:
            continue
        stamp = int(seconds) * 1_000_000_000 + int(fraction.ljust(9, '0'))
        if goal_sent_ns <= stamp <= observation_end_ns:
            events.append({'event': event, 'since_goal_send_s': (stamp - goal_sent_ns) / 1e9})
    return sorted(events, key=lambda entry: entry['since_goal_send_s'])


def validate_outcome(capture):
    scenario = capture['scenario']
    if scenario in ('cancel', 'progress-failure', 'bounded-stall-cancel'):
        assert terminal_output_stopped(capture['terminal_commands']), 'terminal navigation retained nonzero DRIVE output'
    if scenario in ('reach', 'transient-stall'):
        assert capture['status'] == 4, 'navigation did not succeed'
        assert capture['drive_nonzero'], 'Nav2 never commanded motion'
        assert capture['distance_m'] > .25, 'feedback plant did not traverse a path'
        assert capture['position_error_m'] <= .25, 'plant missed commanded map position'
        assert capture['yaw_error_rad'] <= .50, 'plant missed commanded heading'
        if scenario == 'transient-stall':
            assert capture['frozen_end_pose'] == capture['frozen_start_pose'], 'frozen plant moved'
            assert stall_recovery_evidence('\n'.join(capture['stall_recovery_log'])), 'no actual progress failure and contextual retry'
            milestones = capture['milestones_s']
            assert milestones['goal_accepted'] < milestones['plant_thawed'] < milestones['goal_result_received']
            assert 'cancel_requested' not in milestones, 'transient stall received a cancel'
            assert capture['stopped'], 'transient stall did not stop at the goal'
            validate_terminal_feedback(capture)
            assert capture['case_elapsed_s'] <= 120., 'transient stall exceeded original budget'
    elif scenario == 'cancel':
        assert capture['status'] == 5, 'canceled goal did not terminate canceled'
        assert capture['stopped'], 'plant kept moving after cancellation'
    elif scenario == 'bounded-stall-cancel':
        assert capture['status'] in (5, 6), 'stalled navigation succeeded or did not terminate'
        assert capture['no_success_before_cancel'], 'stalled navigation succeeded before cancellation'
        assert stall_recovery_evidence('\n'.join(capture['stall_recovery_log'])), 'no actual progress failure and contextual retry'
        assert capture['world_pose'] == capture['frozen_start_pose'], 'frozen plant moved'
        assert capture['stopped'], 'stalled plant did not stop'
        assert capture['case_elapsed_s'] <= 120., 'stall case exceeded original budget'
    elif scenario == 'progress-failure':
        assert capture['status'] == 6, 'frozen plant did not abort after bounded recovery'
        assert capture['stopped'], 'terminal navigation failure left motion commanded'
        assert capture['world_pose'] == capture['frozen_start_pose'], 'frozen plant moved'
        assert 'cancel_requested' not in capture['milestones_s'], 'natural exhaustion received a cancel'
        assert capture['case_elapsed_s'] <= 120., 'natural exhaustion exceeded original budget'
    elif scenario == 'blocked-goal':
        assert capture['status'] == 6, 'outside-map goal did not abort'
        assert capture['case_elapsed_s'] <= 120., 'original case budget exceeded'
        assert capture['planner_failure_observed'], 'actual planner failure not observed'
        assert capture['actual_recovery_stages'] == ['backup', 'spin', 'wait'] * 2 + ['backup'], 'full behavior sequence missing'
        assert capture['outer_recovery_stages'] == ['backup', 'clear', 'spin', 'wait'] * 2 + ['backup'], 'full outer sequence missing'
        assert capture['full_outer_clears'] == 2, 'full outer clearing sequence missing'
        assert capture['navigate_error_code'] != 0, 'terminal planner error code missing'
        assert capture['actual_backup_motion'] and capture['actual_spin_motion'], 'recovery feedback motion missing'
        assert capture['drive_nonzero'] and capture['stopped'], 'plant motion or terminal stop missing'
        validate_terminal_feedback(capture)
    elif scenario in ('stale-scan', 'lidar-off', 'origin-change', 'false-amcl-jump'):
        assert capture['stopped'], 'stale scans did not stop the feedback plant'
        assert capture['blocked_nonzero'], 'stale scan hold forwarded nonzero DRIVE'
    else:
        raise AssertionError('unknown navigation scenario')


def validate_terminal_feedback(capture):
    assert capture['terminal_observation_s'] >= .6, 'terminal observation incomplete'
    assert capture['terminal_feedback_fresh'], 'no stopped feedback after terminal status'
    baseline = capture['terminal_latched_drive']
    assert isinstance(baseline, str), 'terminal DRIVE baseline absent'
    bounded_commands = [(0, baseline)] + capture['terminal_commands']
    assert terminal_output_stopped(bounded_commands), 'terminal navigation did not hold zero DRIVE within the observation'
    assert terminal_output_stopped(bounded_commands + capture['post_terminal_commands']), 'terminal navigation revived nonzero DRIVE after zero'


def terminal_output_stopped(commands):
    drives = [tuple(map(float, line.split(':')[1:])) for _, line in commands
              if line.startswith('DRIVE:')]
    if not drives or any(len(values) != 2 for values in drives):
        return False
    stopped = [all(abs(value) < .001 for value in values) for values in drives]
    # The last BackUp or FollowPath can finish before its zero crosses the
    # smoother. Zero must arrive inside the observation and remain zero.
    return any(stopped) and all(stopped[stopped.index(True):])


def stall_recovery_evidence(log):
    markers = (
        '[controller_server]: Failed to make progress',
        '[local_costmap.local_costmap]: Received request to clear entirely the local_costmap',
        '[controller_server]: Received a goal, begin computing control effort.')
    evidence = []
    for line in log.splitlines():
        if markers[len(evidence)] in line:
            evidence.append(line)
            if len(evidence) == len(markers):
                return evidence
    return []


def outer_recovery_stages(log):
    markers = [('local', '[local_costmap.local_costmap]: Received request to clear entirely the local_costmap'),
               ('global', '[global_costmap.global_costmap]: Received request to clear entirely the global_costmap')]
    markers += [(name, '[behavior_server]: Running ' + name) for name in ('backup', 'spin', 'wait')]
    events = [name for line in log.splitlines() for name, marker in markers if marker in line]
    return ['clear' if name == 'global' else name for i, name in enumerate(events)
            if name in ('backup', 'spin', 'wait') or (name == 'global' and i and events[i-1] == 'local')]
