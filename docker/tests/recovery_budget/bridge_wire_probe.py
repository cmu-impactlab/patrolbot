"""Private fixture input to the real epoch/TCP writer; no ROS command ingress."""
import json
import os
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import threading
import time
from uuid import UUID

assert os.environ.get('PATROLBOT_ISOLATED_TEST') == '1'
assert {p.name for p in Path('/sys/class/net').iterdir()} == {'lo'}
assert int(os.environ['ROS_DOMAIN_ID']) >= 90
sys.path.insert(0, str(Path(__file__).resolve().parents[3]
    / 'ros2_ws/src/patrolbot_bridge/test'))
from test_fake_sbc_integration import build_harness, wait_until
from geometry_msgs.msg import Twist


def respond(value):
    print(json.dumps(value), flush=True)


def main():
    with TemporaryDirectory(prefix='retirement-writer-') as state:
        os.environ['PATROLBOT_STATE_DIR'] = state
        authority = object()
        with build_harness(receive_timeout=3., test_drive_authority=authority) as (fake, bridge, _, __):
            gate = bridge._drive_generations
            parent = holder = owner = receipt = None
            delayed = None
            release = threading.Event()
            delayed_result = []
            boundary = None
            session = bridge._session_generation

            def wire():
                with fake._lock:
                    return [line for connection, line in fake.received
                            if connection == session and line.startswith('DRIVE:')]

            def write(binding, linear):
                msg = Twist()
                msg.linear.x = linear
                return bridge.cmd_vel_callback(msg, drive_holder=binding)

            respond({'ready': True})
            try:
                for line in sys.stdin:
                    operation, *payload = json.loads(line)
                    if operation == 'parent':
                        action, goal = payload
                        goal_id = UUID(hex=goal)
                        previous = parent
                        if previous is not None:
                            assert gate.open_parent(authority, action, goal_id) is None
                        parent = gate.open_parent(authority, action, goal_id, receipt=receipt)
                        assert parent is not None
                        if previous is not None:
                            assert gate.retire_parent(authority, previous) is None
                        respond(True)
                    elif operation == 'write':
                        child, linear = payload
                        assert linear == -.05, 'unexpected actuator input in the BackUp fixture'
                        if holder is None:
                            owner = gate.reserve_child(authority, parent, UUID(hex=child))
                            assert owner is not None
                            holder = gate.begin(authority, owner, 'held_backup', parent=parent,
                                                accepted_child=owner.child)
                            assert holder is not None
                        assert owner.child == UUID(hex=child)
                        accepted = write(holder, linear)
                        if accepted:
                            assert wait_until(lambda: f'DRIVE:{linear}:0.0' in wire())
                        if delayed is None:
                            # Capture the exact old binding before closure, execute after zero.
                            def retained(binding=holder):
                                assert release.wait(100.)
                                delayed_result.append(write(binding, -.07))
                            delayed = threading.Thread(target=retained)
                            delayed.start()
                        respond(accepted)
                    elif operation == 'retire':
                        goal, = payload
                        assert parent.goal == UUID(hex=goal)
                        before = len(wire())
                        receipt = gate.retire_parent(authority, parent, child_receipt=receipt)
                        assert receipt is not None, 'no completed local zero write'
                        assert wait_until(lambda: 'DRIVE:0.0:0.0' in wire()[before:])
                        zero = wire().index('DRIVE:0.0:0.0', before)
                        if boundary is None:
                            boundary = zero
                            assert 'DRIVE:-0.05:0.0' in wire()[:zero]
                            release.set()
                            delayed.join(timeout=2.)
                            assert delayed_result == [False]
                        respond(dict(parent=goal, zero_index=zero, closed_at=time.monotonic()))
                    elif operation == 'check':
                        assert boundary is not None and delayed_result == [False]
                        assert write(holder, -.09) is False
                        # Independent zero is an ordered stream barrier after all challenges.
                        before = len(wire())
                        assert write(None, 0.) is True
                        assert wait_until(lambda: len(wire()) > before)
                        commands = wire()
                        assert all(line == 'DRIVE:0.0:0.0' for line in commands[boundary:])
                        assert bridge._session_generation == session and fake.connections == 1
                        respond(dict(commands=commands, zero_index=boundary,
                                     delayed_result=delayed_result, session=session,
                                     fake_port=fake.port, nonzero_after_zero=0,
                                     parent=owner.parent.hex, child=owner.child.hex))
                    else:
                        raise AssertionError(operation)
            finally:
                release.set()
                if delayed is not None:
                    delayed.join(timeout=2.)


if __name__ == '__main__':
    main()
