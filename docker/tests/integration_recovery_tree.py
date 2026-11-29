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
import subprocess
import threading
import time
from functools import partial
import xml.etree.ElementTree as ET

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
from rclpy.action.server import CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from tf2_ros import StaticTransformBroadcaster
from recovery_tree_capture import validate
from recovery_budget.budget_capture import validate_budget

parser = argparse.ArgumentParser()
parser.add_argument('--tree', choices=('to-pose','through-poses'), required=True)
parser.add_argument('--mode', choices=('exhaust', 'fault-clears', 'budget-follow', 'budget-backup', 'budget-thaw'),
    required=True)
parser.add_argument('--output', type=Path, required=True)
args = parser.parse_args()
budget_probe = args.mode.startswith('budget-')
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
        return CancelResponse.ACCEPT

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
        if (args.mode, kind) in (('budget-follow', 'follow'), ('budget-backup', 'backup')):
            until(lambda: handle.is_cancel_requested)
            handle.canceled()
            record_motion(kind, 'canceled', handle)
            return result
        if args.mode == 'budget-thaw' and kind == 'follow':
            following_since = time.monotonic()
            while time.monotonic() - following_since < 61.:
                if handle.is_cancel_requested:
                    handle.canceled()
                    record_motion(kind, 'canceled', handle)
                    return result
                msg = Odometry()
                msg.header.frame_id = 'odom'
                msg.header.stamp = node.get_clock().now().to_msg()
                msg.pose.pose.orientation.w = 1.
                msg.pose.pose.position.x = .22 * (time.monotonic() - following_since)
                progress_odom.publish(msg)
                time.sleep(.05)
        if kind != 'plan':
            record_motion(kind, 'succeeded', handle)
        handle.succeed(); return result
    servers = [ActionServer(node, action, name, execute_callback=partial(execute,kind,action),
            callback_group=group, **(dict(handle_accepted_callback=partial(accept_child,kind),
            cancel_callback=partial(cancel_child,kind)) if budget_probe and kind != 'plan' else {}))
        for action,name,kind in [(ComputePathToPose,'compute_path_to_pose','plan'),
            (ComputePathThroughPoses,'compute_path_through_poses','plan'),
            (FollowPath,'follow_path','follow'), (BackUp,'backup','backup'),
            (Spin,'spin','spin'), (Wait,'wait','wait')]]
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
    executor = MultiThreadedExecutor(num_threads=4); executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True); thread.start()
    command = [str(binary),'--ros-args',
        '--params-file',str(share/'config/nav2_params.yaml'),
        '-p','default_nav_to_pose_bt_xml:='+str(tree_files['to-pose']),
        '-p','default_nav_through_poses_bt_xml:='+str(tree_files['through-poses'])]
    if budget_probe:
        command += ['-p', 'plugin_lib_names:=[patrolbot_offline_recovery_budget]',
            '-p', 'error_code_names:=[recovery_budget_error_code]']
    process = subprocess.Popen(command)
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
    handle = wait(client.send_goal_async(goal)); assert handle.accepted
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
    capture['elapsed_s'] = time.monotonic()-started
    capture['contextual_clear_calls'] = capture['events'].count('clear-local') - capture['events'].count('clear-global')
except Exception as error:
    capture['failure'] = str(error)
    raise
finally:
    signal.alarm(0)
    if process is not None:
        process.terminate()
        try: process.wait(timeout=5.)
        except subprocess.TimeoutExpired: process.kill(); process.wait(timeout=5.)
        capture['navigator_exit_code'] = process.returncode
    if executor is not None: executor.shutdown(timeout_sec=2.)
    if node is not None: node.destroy_node()
    if rclpy.ok(): rclpy.shutdown()
    capture['elapsed_s'] = time.monotonic()-started
    if 'status' in capture:
        try:
            (validate_budget if budget_probe else validate)(capture)
            capture['passed'] = True
        except AssertionError as error:
            capture.update(passed=False, failure=str(error))
    args.output.write_text(json.dumps(capture, indent=2)+'\n')
    print(json.dumps({'event':'production_recovery_tree',**capture}),flush=True)
assert capture['passed'], capture.get('failure', 'recovery capture incomplete')
