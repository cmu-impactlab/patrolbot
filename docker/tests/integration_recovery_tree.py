"""Real installed BT navigator; synthetic typed action responses, not robot dynamics.

Run each mode/tree separately in a network-none container with candidate overlay.
The ordinary modes exercise the installed production trees unchanged. The
budget modes generate separate test XML around the same recovery subtrees and
load a fixture-only plugin. None of the synthetic modes exercises a real base.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import threading
import time
from functools import partial
import xml.etree.ElementTree as ET
from uuid import uuid4

assert os.environ.get('PATROLBOT_ISOLATED_TEST') == '1'
assert {p.name for p in Path('/sys/class/net').iterdir()} == {'lo'}
assert int(os.environ.get('ROS_DOMAIN_ID', '0')) >= 90
import rclpy
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from geometry_msgs.msg import PoseStamped, TransformStamped
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from nav_msgs.msg import Odometry, Path as NavPath
from nav2_msgs.action import (NavigateToPose, NavigateThroughPoses, ComputePathToPose,
    ComputePathThroughPoses, FollowPath, BackUp, Spin, Wait)
from nav2_msgs.srv import ClearEntireCostmap, IsPathValid
from rclpy.action import ActionClient, ActionServer
from rclpy.action.server import CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from tf2_ros import StaticTransformBroadcaster
from unique_identifier_msgs.msg import UUID as GoalUUID
from recovery_tree_capture import validate
from recovery_budget.budget_capture import validate_budget
from recovery_budget.retirement_fixture import SyntheticMotionFence, validate_retirement

RETIREMENT_MODES = ('budget-reject-cancel', 'budget-late-ack')
parser = argparse.ArgumentParser()
parser.add_argument('--tree', choices=('to-pose','through-poses'), required=True)
parser.add_argument('--mode', choices=('exhaust', 'fault-clears', 'budget-follow', 'budget-backup',
        'budget-thaw', *RETIREMENT_MODES),
    required=True)
parser.add_argument('--output', type=Path, required=True)
parser.add_argument('--bridge-wire', action='store_true',
    help='fixture-only real bridge writer join for budget-reject-cancel')
args = parser.parse_args()
assert not args.bridge_wire or args.mode == 'budget-reject-cancel'
budget_probe = args.mode.startswith('budget-')
retirement_probe = args.mode in RETIREMENT_MODES
target_x = 13.42 if args.mode == 'budget-thaw' else 1.
started = time.monotonic()
deadline = started + 120.
def alarm(_signal, _frame):
    raise TimeoutError('original 120-second case budget exceeded')
signal.signal(signal.SIGALRM, alarm)
signal.alarm(120)
def until(predicate):
    while time.monotonic() < deadline:
        if predicate(): return
        time.sleep(.01)
    raise TimeoutError('original 120-second case budget exceeded')
def wait(future):
    until(future.done)
    return future.result()

share = Path(get_package_share_directory('patrolbot_navigation'))
trees = share / 'config/behavior_trees'
tree_files = {'to-pose': trees / 'navigate_recovery_always_try.xml',
    'through-poses': trees / 'navigate_through_poses_recovery_always_try.xml'}
selected = tree_files[args.tree]
capture = dict(mode=args.mode, tree=args.tree, physical_acceptance=False,
    acceptance_mode='production-tree-injected-actions', natural_frozen_exhaustion_passed=False,
    tree_sha256=hashlib.sha256(selected.read_bytes()).hexdigest(),
    follow_calls=0, recovery_actions=[], events=[], passed=False)
if budget_probe:
    capture.update(acceptance_mode='offline-recovery-budget-injected-actions', motion_events=[])
    for kind, original in tree_files.items():
        xml = ET.parse(original)
        tree = xml.find('./BehaviorTree')
        original_root, = tree
        tree.remove(original_root)
        guard = ET.SubElement(tree, 'FrozenRecoveryGuard',
            error_code_id='{recovery_budget_error_code}')
        if retirement_probe:
            guard.set('fence_motion', 'true')
        guard.append(original_root)
        follow, = original_root.iter('FollowPath')
        follow.tag = 'ObservedFollowPath'
        candidate = args.output.with_name(f'budget-{kind}.xml')
        xml.write(candidate, encoding='utf-8')
        tree_files[kind] = candidate
    capture['candidate_tree_sha256'] = hashlib.sha256(tree_files[args.tree].read_bytes()).hexdigest()
binary = Path(get_package_prefix('nav2_bt_navigator')) / 'lib/nav2_bt_navigator/bt_navigator'
assert str(binary).startswith('/opt/patrolbot_nav2/install/'), 'patched production navigator overlay unavailable'
capture.update(navigator_binary=str(binary), navigator_binary_sha256=hashlib.sha256(binary.read_bytes()).hexdigest())
process = executor = node = None
retire_local = retire_remote = None
fence = None
if retirement_probe:
    capture['acceptance_mode'] = 'offline-recovery-retirement-injected-actions'
    capture['case_started_at'] = started
    if args.bridge_wire:
        from recovery_budget.bridge_wire_fixture import BridgeWireFence
        fence = BridgeWireFence(args.output.with_name('bridge.log'))
        capture['acceptance_mode'] = 'offline-private-retirement-real-bridge-direct-input'
    else:
        fence = SyntheticMotionFence()
    child_cleanup = threading.Event()
    release_late_goal = threading.Event()
    held_children = []
    motion_requests = []
try:
    rclpy.init()
    node = rclpy.create_node('isolated_recovery_actions')
    group = ReentrantCallbackGroup()
    transform = TransformStamped()
    transform.header.frame_id = 'map'; transform.child_frame_id = 'base_link'
    transform.header.stamp = node.get_clock().now().to_msg()
    transform.transform.rotation.w = 1.
    broadcaster = StaticTransformBroadcaster(node); broadcaster.sendTransform(transform)
    odom_pub = node.create_publisher(Odometry, '/odom', 10)
    if args.mode == 'budget-thaw':
        progress_odom = node.create_publisher(Odometry, '/patrolbot_test/recovery_budget_progress', 1)
    def odom():
        msg = Odometry(); msg.header.frame_id = 'map'; msg.child_frame_id = 'base_link'
        msg.header.stamp = node.get_clock().now().to_msg(); msg.pose.pose.orientation.w = 1.
        odom_pub.publish(msg)
    timer = node.create_timer(.05, odom)

    def record_motion(kind, event, handle):
        if budget_probe:
            capture['motion_events'].append(dict(kind=kind, event=event,
                child_id=bytes(handle.goal_id.uuid).hex(), elapsed_s=time.monotonic()-started))

    def accept_child(kind, handle):
        record_motion(kind, 'accepted', handle)
        handle.execute()

    def cancel_child(kind, handle):
        record_motion(kind, 'cancel_requested', handle)
        if args.mode == 'budget-reject-cancel' and kind == 'backup':
            return CancelResponse.REJECT
        return CancelResponse.ACCEPT

    def admit_child(kind, _goal):
        motion_requests.append(kind)
        if not fence.allows_new_child():
            return GoalResponse.REJECT
        if args.mode == 'budget-late-ack' and kind == 'backup':
            capture['late_request_at'] = time.monotonic()
            until(release_late_goal.is_set)
        return GoalResponse.ACCEPT

    def held_motion(kind, handle):
        child = bytes(handle.goal_id.uuid).hex()
        velocity = -.05 if kind == 'backup' else .22
        while not child_cleanup.is_set():
            if handle.is_cancel_requested:
                handle.canceled()
                record_motion(kind, 'canceled', handle)
                return
            fence.write(child, velocity)
            time.sleep(.02)
        handle.abort()
        record_motion(kind, 'fixture_cleanup', handle)

    def execute(kind, action, handle):
        capture['events'].append(kind)
        result = action.Result()
        if kind == 'follow':
            capture['follow_calls'] += 1
            attempts_to_fail = 2 if budget_probe else 8
            if args.mode == 'exhaust' or capture['follow_calls'] <= attempts_to_fail:
                result.error_code = result.FAILED_TO_MAKE_PROGRESS
                record_motion(kind, 'progress_failed', handle)
                handle.abort(); return result
        elif kind == 'plan':
            pose = PoseStamped(); pose.header.frame_id = 'map'; pose.pose.orientation.w = 1.
            target = PoseStamped(); target.header.frame_id = 'map'; target.pose.position.x = target_x; target.pose.orientation.w = 1.
            result.path = NavPath(); result.path.header.frame_id = 'map'; result.path.poses = [pose,target]
        else:
            capture['recovery_actions'].append(kind)
        if (args.mode, kind) in (
                ('budget-late-ack', 'follow'), ('budget-reject-cancel', 'backup')):
            held_children.append(handle)
            held_motion(kind, handle)
            return result
        if args.mode == 'budget-late-ack' and kind == 'backup':
            capture['unsafe_child_id'] = bytes(handle.goal_id.uuid).hex()
            assert not fence.write(capture['unsafe_child_id'], -.05), 'late child could write output'
            handle.abort()
            record_motion(kind, 'output_rejected', handle)
            return result
        if (args.mode, kind) in (('budget-follow', 'follow'), ('budget-backup', 'backup')):
            until(lambda: handle.is_cancel_requested)
            handle.canceled()
            record_motion(kind, 'canceled', handle)
            return result
        if args.mode == 'budget-thaw' and kind == 'follow':
            following_since = time.monotonic()
            child_frame = 'fixture_follow_path_' + bytes(handle.goal_id.uuid).hex()
            while time.monotonic() - following_since < 61.:
                if handle.is_cancel_requested:
                    handle.canceled()
                    record_motion(kind, 'canceled', handle)
                    return result
                msg = Odometry()
                msg.header.frame_id = 'odom'
                msg.child_frame_id = child_frame
                msg.header.stamp = node.get_clock().now().to_msg()
                msg.pose.pose.orientation.w = 1.
                msg.pose.pose.position.x = .22 * (time.monotonic() - following_since)
                progress_odom.publish(msg)
                time.sleep(.05)
        if kind != 'plan':
            record_motion(kind, 'succeeded', handle)
        handle.succeed(); return result
    servers = []
    for interface, name, kind in (
            (ComputePathToPose, 'compute_path_to_pose', 'plan'),
            (ComputePathThroughPoses, 'compute_path_through_poses', 'plan'),
            (FollowPath, 'follow_path', 'follow'), (BackUp, 'backup', 'backup'),
            (Spin, 'spin', 'spin'), (Wait, 'wait', 'wait')):
        callbacks = {}
        if budget_probe and kind != 'plan':
            callbacks.update(handle_accepted_callback=partial(accept_child, kind),
                cancel_callback=partial(cancel_child, kind))
            if retirement_probe:
                callbacks['goal_callback'] = partial(admit_child, kind)
        servers.append(ActionServer(node, interface, name, execute_callback=partial(execute, kind, interface),
            callback_group=group, **callbacks))
    def clear(kind, request, response):
        capture['events'].append(kind)
        # Outer clearing always clears local THEN global; contextual controller clearing is local-only.
        if kind == 'clear-global': capture['recovery_actions'].append('clear')
        return response
    services = [node.create_service(ClearEntireCostmap, name, partial(clear,kind), callback_group=group)
        for name,kind in [('local_costmap/clear_entirely_local_costmap','clear-local'),
                          ('global_costmap/clear_entirely_global_costmap','clear-global')]]
    if budget_probe:
        def path_valid(_request, response):
            response.is_valid = True
            return response

        services.append(node.create_service(IsPathValid, 'is_path_valid', path_valid, callback_group=group))
    if retirement_probe:
        retire_local, retire_remote = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        capture['retirement_parents'] = []
        capture['retirement_ack_at'] = []
        def retire_motion():
            previous_reply = None
            while True:
                request = retire_local.recv(34)
                if not request:
                    return
                assert len(request) == 33 and request[:1] == b'R' and any(request[1:17])
                if args.bridge_wire:
                    fence.retire_parent(request[1:17].hex())
                else:
                    fence.retire()
                capture['retirement_parents'].append(request[1:17].hex())
                # Challenge the real guard with a wrong parent and a wrong token.
                wrong_parent = bytearray(b'A' + request[1:]); wrong_parent[1] ^= 1
                wrong_token = bytearray(b'A' + request[1:]); wrong_token[17] ^= 1
                retire_local.send(wrong_parent)
                retire_local.send(wrong_token)
                if previous_reply is not None:
                    retire_local.send(previous_reply)
                time.sleep(.15)
                acknowledged = time.monotonic()
                capture.setdefault('fence_response_at', acknowledged)
                capture['retirement_ack_at'].append(acknowledged)
                previous_reply = b'A' + request[1:]
                if args.bridge_wire:
                    capture.setdefault('private_replies', []).append(dict(
                        request=request.hex(), reply=previous_reply.hex()))
                retire_local.send(previous_reply)

        threading.Thread(target=retire_motion, daemon=True).start()
    executor = MultiThreadedExecutor(num_threads=4); executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True); thread.start()
    command = [str(binary),'--ros-args',
        '--params-file',str(share/'config/nav2_params.yaml'),
        '-p','default_nav_to_pose_bt_xml:='+str(tree_files['to-pose']),
        '-p','default_nav_through_poses_bt_xml:='+str(tree_files['through-poses'])]
    if budget_probe:
        command += ['-p', 'plugin_lib_names:=[patrolbot_offline_recovery_budget]',
            '-p', 'error_code_names:=[recovery_budget_error_code]']
    environment = os.environ.copy()
    if retirement_probe:
        environment['PATROLBOT_RETIRE_FD'] = str(retire_remote.fileno())
    process = subprocess.Popen(command, env=environment,
        pass_fds=(retire_remote.fileno(),) if retirement_probe else ())
    if retirement_probe:
        retire_remote.close()
    change = node.create_client(ChangeState, '/bt_navigator/change_state')
    assert change.wait_for_service(timeout_sec=15.), 'navigator lifecycle unavailable'
    for transition in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
        request = ChangeState.Request(); request.transition.id = transition
        assert wait(change.call_async(request)).success, 'navigator lifecycle transition failed'
    action = NavigateToPose if args.tree == 'to-pose' else NavigateThroughPoses
    client = ActionClient(node, action, 'navigate_to_pose' if args.tree == 'to-pose' else 'navigate_through_poses')
    assert client.wait_for_server(timeout_sec=10.)
    goal = action.Goal(); pose = PoseStamped(); pose.header.frame_id = 'map'
    pose.header.stamp = node.get_clock().now().to_msg(); pose.pose.position.x = target_x; pose.pose.orientation.w = 1.
    if args.tree == 'to-pose': goal.pose = pose
    elif hasattr(goal.poses,'goals'): goal.poses.header.frame_id = 'map'; goal.poses.goals = [pose]
    else: goal.poses = [pose]
    goal_options = {}
    if args.bridge_wire:
        parent_id = uuid4()
        fence.open_parent('navigate_to_pose' if args.tree == 'to-pose' else
                          'navigate_through_poses', parent_id.hex)
        goal_options['goal_uuid'] = GoalUUID(uuid=list(parent_id.bytes))
    handle = wait(client.send_goal_async(goal, **goal_options)); assert handle.accepted
    if args.bridge_wire:
        assert bytes(handle.goal_id.uuid) == parent_id.bytes
    completed = wait(handle.get_result_async())
    capture['status'] = completed.status
    if budget_probe:
        capture['result_elapsed_s'] = time.monotonic() - started
        capture['result_error_code'] = completed.result.error_code
        capture['goal_id'] = bytes(handle.goal_id.uuid).hex()
        # Continue observing before teardown to detect late accepts and
        # distinguish a real child result from coincident shutdown.
        time.sleep(.25)
        capture['motion_events_before_shutdown'] = list(capture['motion_events'])
    if retirement_probe:
        capture['result_at'] = started + capture['result_elapsed_s']
        if args.mode == 'budget-late-ack':
            release_late_goal.set()
            until(lambda: any(event['event'] == 'output_rejected' for event in capture['motion_events']))
            capture['late_request_before_fence'] = capture['late_request_at'] < fence.snapshot()['closed_at']
        else:
            unsafe_child, = held_children
            capture['unsafe_child_id'] = bytes(unsafe_child.goal_id.uuid).hex()
            until(lambda: capture['unsafe_child_id'] in fence.snapshot()['rejected_children'])
            capture['child_active_before_cleanup'] = unsafe_child.is_active
        capture['accepted_before_second_goal'] = sum(e['event'] == 'accepted' for e in capture['motion_events'])
        capture['requests_before_second_goal'] = len(motion_requests)
        if args.bridge_wire:
            parent_id = uuid4()
            fence.open_parent('navigate_to_pose' if args.tree == 'to-pose' else
                              'navigate_through_poses', parent_id.hex)
            goal_options['goal_uuid'] = GoalUUID(uuid=list(parent_id.bytes))
        second = wait(client.send_goal_async(goal, **goal_options))
        assert second.accepted, 'replacement did not reach the navigator fence'
        capture['second_goal_id'] = bytes(second.goal_id.uuid).hex()
        if args.bridge_wire:
            assert capture['second_goal_id'] == parent_id.hex
        second_result = wait(second.get_result_async())
        capture['second_result_at'] = time.monotonic()
        capture['second_status'] = second_result.status
        capture['second_error_code'] = second_result.result.error_code
        capture['requests_after_second_goal'] = len(motion_requests)
        direct = ActionClient(node, FollowPath, 'follow_path')
        assert direct.wait_for_server(timeout_sec=5.)
        capture['direct_follow_refused'] = not wait(direct.send_goal_async(FollowPath.Goal())).accepted
        time.sleep(.25)
        capture['accepted_after_second_goal'] = sum(e['event'] == 'accepted' for e in capture['motion_events'])
        capture['requests_after_direct'] = len(motion_requests)
        capture['output_fence'] = fence.snapshot()
        if args.bridge_wire:
            capture['bridge_wire'] = fence.check()
            assert capture['bridge_wire']['parent'] == capture['goal_id']
            assert capture['bridge_wire']['child'] == capture['unsafe_child_id']
            assert [r['parent'] for r in capture['bridge_wire']['retirements']] == [
                capture['goal_id'], capture['second_goal_id']]
            for exchange in capture['private_replies']:
                assert exchange['reply'] == '41' + exchange['request'][2:]
        capture['motion_events_before_shutdown'] = list(capture['motion_events'])
    capture['elapsed_s'] = time.monotonic()-started
    capture['contextual_clear_calls'] = capture['events'].count('clear-local') - capture['events'].count('clear-global')
except Exception as error:
    capture['failure'] = str(error)
    raise
finally:
    signal.alarm(0)
    if retirement_probe:
        child_cleanup.set()
        release_late_goal.set()
    if process is not None:
        process.terminate()
        try: process.wait(timeout=5.)
        except subprocess.TimeoutExpired: process.kill(); process.wait(timeout=5.)
        capture['navigator_exit_code'] = process.returncode
    if retire_remote is not None: retire_remote.close()
    if retire_local is not None: retire_local.close()
    if executor is not None: executor.shutdown(timeout_sec=2.)
    if node is not None: node.destroy_node()
    if rclpy.ok(): rclpy.shutdown()
    if args.bridge_wire and fence is not None:
        if not fence.client.close():
            capture['failure'] = 'bridge probe did not shut down cleanly'
    capture['elapsed_s'] = time.monotonic()-started
    if 'status' in capture:
        try:
            if 'failure' not in capture:
                check = validate_retirement if retirement_probe else (validate_budget if budget_probe else validate)
                check(capture)
                capture['passed'] = True
        except AssertionError as error:
            capture.update(passed=False, failure=str(error))
    args.output.write_text(json.dumps(capture, indent=2)+'\n')
    print(json.dumps({'event':'production_recovery_tree',**capture}),flush=True)
assert capture['passed'], capture.get('failure', 'recovery capture incomplete')
