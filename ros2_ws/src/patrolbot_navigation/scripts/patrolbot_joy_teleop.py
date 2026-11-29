#!/usr/bin/env python3
"""
PatrolBot Joystick Teleop — Logitech F710 (XInput, switch on 'X').

Hold **RB (deadman)** to take manual control; release to hand control back to
the operator. A rising RB edge requests cancellation of both Nav2 navigation
actions. Unknown cancellation retains a zero hold after release; known goals
require terminal evidence before this producer goes silent.

Drive with the **left analog stick** (smooth/proportional) OR the **D-pad**
(falls back to it if the stick is centered). Output is **acceleration-ramped**
at a fixed rate, so motion is smooth — never chunky — even from the digital D-pad.

  LB + RB + LT + RT = toggle main LiDAR power once; release all to rearm
  RB (5)  = deadman / enable
  left stick Y (axis 1) or D-pad Y (axis 7) = forward / reverse
  left stick X (axis 0) or D-pad X (axis 6) = turn
  A (0) / Y (3) = decrease / increase MAX LINEAR speed
  X (2) / B (1) = decrease / increase MAX ANGULAR speed

Drive indices verified live on the robot 2026-06-27. LB/trigger chord indices
and polarity still require live confirmation before feature acceptance. If
forward/back or left/right is reversed, flip the matching *_SIGN constant below and restart.
"""
import math
import os
from uuid import uuid4

import rclpy
from action_msgs.msg import GoalStatusArray
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import Twist
from patrolbot_interfaces.msg import BaseState
from patrolbot_interfaces.srv import SetLidarPower
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_action_status_default
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from patrolbot_bridge.manual_undock_policy import START_BUTTON, neutral_input

from joystick_policy import (
    ANG_SIGN,
    AX_ANG,
    AX_DPAD_ANG,
    AX_DPAD_LIN,
    AX_LIN,
    BTN_DEADMAN,
    DPAD_ANG_SIGN,
    DPAD_LIN_SIGN,
    JOY_TIMEOUT,
    LIN_SIGN,
    LidarChord,
    adjust_trim,
    NavigationCancelEvidence,
    apply_deadzone,
    axis_value,
    button_pressed,
    ramp_toward,
    rising_edge,
)

# ---- Button map (Logitech F710, XInput) ----
BTN_LIN_DOWN = 0   # A  -> slower linear
BTN_LIN_UP = 3     # Y  -> faster linear
BTN_ANG_DOWN = 2   # X  -> slower angular
BTN_ANG_UP = 1     # B  -> faster angular

# Retry cancel-all while retaining the existing manual zero hold.
NAV_CANCEL_RETRY = 0.25
BASE_STATE_TIMEOUT = 0.5


class JoyTeleop(Node):
    def __init__(self):
        super().__init__('p3dxJoyTeleop')

        # Live-adjustable speed limits (A/Y, X/B)
        # The SBC rejects ordinary DRIVE commands above 0.30 m/s. Keep both
        # the default and the operator-adjustable ceiling at that hardware
        # contract so full-stick input can never become an on/off command.
        self.declare_parameter('max_linear', 0.30)    # m/s at full stick
        self.declare_parameter('max_angular', 0.7)    # rad/s at full stick
        self.declare_parameter('min_linear', 0.05)
        self.declare_parameter('max_linear_cap', 0.30)
        self.declare_parameter('min_angular', 0.1)
        self.declare_parameter('max_angular_cap', 0.70)
        self.declare_parameter('linear_step', 0.05)
        self.declare_parameter('angular_step', 0.1)
        self.declare_parameter('deadzone', 0.12)
        self.declare_parameter('accel_linear', 0.7)   # m/s^2 ramp (smoothness)
        self.declare_parameter('accel_angular', 2.0)  # rad/s^2 ramp
        self.declare_parameter('rate', 30.0)          # Hz output

        g = lambda k: self.get_parameter(k).value
        self.max_lin = g('max_linear'); self.max_ang = g('max_angular')
        self.min_lin = g('min_linear'); self.lin_cap = g('max_linear_cap')
        self.min_ang = g('min_angular'); self.ang_cap = g('max_angular_cap')
        # Operator trims remain proportional targets within the administrator's
        # ceiling. A trim minimum must never push a reduced ceiling upward.
        self.lin_cap = max(0.0, min(0.30, self.lin_cap))
        self.ang_cap = max(0.0, min(0.70, self.ang_cap))
        self.min_lin = max(0.0, min(self.min_lin, self.lin_cap))
        self.min_ang = max(0.0, min(self.min_ang, self.ang_cap))
        self.max_lin = max(0.0, min(self.max_lin, self.lin_cap))
        self.max_ang = max(0.0, min(self.max_ang, self.ang_cap))
        self._operator_linear_trim = False
        self._operator_angular_trim = False
        self.lin_step = g('linear_step'); self.ang_step = g('angular_step')
        self.deadzone = g('deadzone')
        self.accel_lin = g('accel_linear'); self.accel_ang = g('accel_angular')
        self.dt = 1.0 / g('rate')

        self.lin_tgt = 0.0; self.ang_tgt = 0.0   # target from sticks
        self.lin_cmd = 0.0; self.ang_cmd = 0.0   # ramped output
        self.active = False                       # RB held
        self.deadman_was_down = False
        self.prev_btns = []
        self.was_pub = False
        self._last_joy = None                     # time of last /joy msg (safety)
        self._joy_rearm_after_ns = self.get_clock().now().nanoseconds
        self._joy_neutral_stamp_ns = None
        self._base_motion_blocked = False
        # Unknown cancellation retains priority-8 zero after manual release.
        self._takeover_pending = False
        self._takeover_generation = 0
        self._last_cancel_at = None
        self._nav_evidence = {name: NavigationCancelEvidence() for name in (
            'navigate_to_pose', 'navigate_through_poses')}
        self._lidar_chord = LidarChord()
        self._lidar_toggle_pending = False
        self._lidar_in_flight = False
        self._base_state = None
        self._base_state_at = None
        self._lidar_generation = None
        self._tuning_hold = False
        self._tuning_require_release = os.environ.get('PATROLBOT_TUNING_ENABLED', '0') == '1'
        try:
            from patrolbot_bridge.tuning_startup import state_expected
            state_dir = os.environ.get('PATROLBOT_TUNING_DIR',
                                       os.path.join(os.environ.get(
                                           'PATROLBOT_STATE_DIR', '/var/lib/patrolbot'), 'config'))
            self._tuning_require_release = self._tuning_require_release or state_expected(state_dir)
        except ImportError:
            # Legacy standalone receivers have no persistent tuning package.
            pass
        self._tuning_deadman_held = False
        self._manual_undock_active = False
        self._undock_require_release = False
        self._undock_input_after_ns = 0

        self.create_subscription(Joy, '/joy', self.joy_cb, 10)
        self.create_subscription(
            BaseState, '/patrolbot/base_state', self._base_state_cb, 10)
        for name in self._nav_evidence:
            self.create_subscription(
                GoalStatusArray, f'/{name}/_action/status',
                lambda message, name=name: self._navigation_status(message, name),
                qos_profile_action_status_default)
        # Remapped to /input/joy in the launch (twist_mux arbitrates above nav).
        self.pub = self.create_publisher(Twist, '/cmd_vel_joy', 10)
        # Deadman evidence for the bridge: lets a human drive during
        # localization recovery while autonomy stays blocked. Stale flag
        # fails closed at the bridge within MANUAL_ACTIVE_TIMEOUT.
        self.manual_pub = self.create_publisher(Bool, "/patrolbot/manual_active", 10)
        self.create_subscription(Bool, '/patrolbot/tuning_hold', self._tuning_hold_cb, 10)
        self.create_subscription(
            Bool, '/patrolbot/manual_undock_active', self._manual_undock_cb, 10)
        self.create_service(Trigger, '/patrolbot/joy_tuning_idle', self._tuning_idle)
        self.nav_cancels = {
            'navigate_to_pose': self.create_client(
                CancelGoal, '/navigate_to_pose/_action/cancel_goal'),
            'navigate_through_poses': self.create_client(
                CancelGoal, '/navigate_through_poses/_action/cancel_goal')}
        self.lidar_power = self.create_client(
            SetLidarPower, '/patrolbot/set_lidar_power')
        self.create_timer(self.dt, self.tick)
        policy_callbacks = (hasattr(self, 'add_post_set_parameters_callback')
                            and hasattr(self, 'add_on_set_parameters_callback'))
        self.declare_parameter('tuning_policy_version', 1 if policy_callbacks else 0)
        if policy_callbacks:
            self.add_on_set_parameters_callback(self._validate_tuning_parameters)
            self.add_post_set_parameters_callback(self._commit_tuning_parameters)

        self.get_logger().info(
            'Joy teleop ready (XInput). Hold RB + left stick (or D-pad) to drive. '
            'LB+RB+LT+RT=LiDAR power (release all to rearm). '
            f'A/Y=linear -/+, X/B=angular -/+. max {self.max_lin} m/s / {self.max_ang} rad/s.')

    def _validate_tuning_parameters(self, parameters):
        from rcl_interfaces.msg import SetParametersResult
        allowed = {'max_linear', 'max_angular', 'min_linear', 'min_angular',
                   'max_linear_cap', 'max_angular_cap'}
        changes = {p.name: p.value for p in parameters if p.name in allowed}
        if not changes:
            return SetParametersResult(successful=True)
        values = {name: self.get_parameter(name).value for name in allowed}
        values.update(changes)
        valid = all(type(value) in (int, float) and math.isfinite(value)
                    and value >= 0 for value in values.values())
        valid = valid and (values['max_linear_cap'] <= .30
                           and values['max_angular_cap'] <= .70
                           and values['min_linear'] <= values['max_linear']
                           <= values['max_linear_cap']
                           and values['min_angular'] <= values['max_angular']
                           <= values['max_angular_cap'])
        # Never mutate a live proportional/ramped command underneath a held
        # controller. Runtime tuning owns the stationary admission boundary.
        valid = valid and self._tuning_hold and not (self.active or self._tuning_deadman_held
                               or abs(self.lin_cmd) > 1e-9
                               or abs(self.ang_cmd) > 1e-9 or self._takeover_pending)
        return SetParametersResult(successful=valid, reason='' if valid else
                                   'Joystick policy requires idle input and coherent safe caps')

    def _commit_tuning_parameters(self, parameters):
        names = {p.name for p in parameters}
        if not names.intersection({'max_linear', 'max_angular', 'min_linear',
                                   'min_angular', 'max_linear_cap', 'max_angular_cap'}):
            return
        self.lin_cap = self.get_parameter('max_linear_cap').value
        self.ang_cap = self.get_parameter('max_angular_cap').value
        self.min_lin = self.get_parameter('min_linear').value
        self.min_ang = self.get_parameter('min_angular').value
        linear = min(self.get_parameter('max_linear').value, self.lin_cap)
        angular = min(self.get_parameter('max_angular').value, self.ang_cap)
        self.max_lin = min(self.max_lin, linear) if self._operator_linear_trim else linear
        self.max_ang = min(self.max_ang, angular) if self._operator_angular_trim else angular
        self.lin_tgt = self.ang_tgt = self.lin_cmd = self.ang_cmd = 0.0
        self.active = False
        self.deadman_was_down = False
        self._last_joy = None

    def _tuning_hold_cb(self, message):
        self._tuning_hold = bool(message.data)
        if self._tuning_hold:
            self._tuning_require_release = True
            self.active = False
            self.lin_tgt = self.ang_tgt = self.lin_cmd = self.ang_cmd = 0.0
            # Stop through the existing priority-8 producer, never a new
            # downstream velocity publisher. No saved input survives release.
            self.pub.publish(Twist())

    def _tuning_idle(self, request, response):
        response.success = bool(self._tuning_hold and not self._tuning_deadman_held
                                and not self.active and not self._takeover_pending
                                and self.lin_cmd == 0.0 and self.ang_cmd == 0.0)
        response.message = 'Tuning idle acknowledged' if response.success else 'Manual input busy'
        return response

    def _base_state_cb(self, message):
        takeover_live = self._takeover_pending or self.active or self.was_pub
        if (getattr(message, 'undock_active', False) or
                getattr(message, 'dock_state', '') == 'FAULT_STOPPED'):
            self._block_undock_input()
        generation_changed = (self._lidar_generation is not None
                              and message.session_generation != self._lidar_generation)
        link_was_connected = self._base_state is None or self._base_state.link_connected
        link_changed = message.link_connected != link_was_connected
        blocked = (not message.link_connected or getattr(message, 'estop_pressed', False)
                   or bool(getattr(message, 'fault_flags', 0)))
        now_ns = self.get_clock().now().nanoseconds
        if generation_changed or link_changed or blocked != self._base_motion_blocked:
            self._suspend_joy(
                now_ns, reset_trims=generation_changed or link_changed, immediate_zero=True)
        self._base_motion_blocked = blocked
        if takeover_live and (generation_changed or
                              (not message.link_connected and link_was_connected)):
            self._begin_manual_takeover()
        self._lidar_generation = message.session_generation
        self._base_state = message
        self._base_state_at = now_ns / 1e9

    def _suspend_joy(self, rearm_after_ns, *, reset_trims, immediate_zero):
        self._joy_rearm_after_ns = rearm_after_ns
        self._joy_neutral_stamp_ns = None
        self._last_joy = None
        self.active = self.deadman_was_down = False
        self.lin_tgt = self.ang_tgt = 0.0
        if immediate_zero:
            self.lin_cmd = self.ang_cmd = 0.0
        self.prev_btns = []
        self._lidar_toggle_pending = False
        self._lidar_chord.reset()
        if reset_trims:
            self.max_lin = max(0.0, min(self.get_parameter('max_linear').value, self.lin_cap))
            self.max_ang = max(0.0, min(self.get_parameter('max_angular').value, self.ang_cap))
            self._operator_linear_trim = self._operator_angular_trim = False

    def _expire_joy(self, now_ns):
        now = now_ns / 1e9
        if self._last_joy is not None and not 0 <= now - self._last_joy <= JOY_TIMEOUT:
            # A queued release from before the outage is not evidence of a
            # release after it. Leave existing coasting/ramp behavior intact.
            self._suspend_joy(now_ns, reset_trims=True, immediate_zero=False)

    def _block_undock_input(self):
        self.active = self.deadman_was_down = False
        self.lin_tgt = self.ang_tgt = self.lin_cmd = self.ang_cmd = 0.
        self._lidar_toggle_pending = False
        self._undock_require_release = True
        self._last_joy = None
        self.pub.publish(Twist())
        self.manual_pub.publish(Bool(data=False))

    def _manual_undock_cb(self, message):
        held = bool(message.data)
        if self._manual_undock_active and not held:
            self._undock_input_after_ns = self.get_clock().now().nanoseconds
        self._manual_undock_active = held
        if held:
            self._block_undock_input()

    def _try_lidar_toggle(self):
        if not self._lidar_toggle_pending or self._takeover_pending:
            return
        # Consume the gesture even on refusal: an ambiguous toggle never retries.
        self._lidar_toggle_pending = False
        now = self.get_clock().now().nanoseconds / 1e9
        if (self._lidar_in_flight or not self._lidar_chord.all_pressed or
                self._last_joy is None or not 0 <= now - self._last_joy <= JOY_TIMEOUT or
                self._lidar_chord.last_stamp is None or
                not 0 <= now - self._lidar_chord.last_stamp <= JOY_TIMEOUT):
            return
        state = self._base_state
        if state is None:
            self.get_logger().warn('LiDAR power requires fresh known base state.')
            return
        age = now - self._base_state_at
        stamped_age = now - (state.header.stamp.sec + state.header.stamp.nanosec / 1e9)
        elapsed = max(age, stamped_age)
        if (not state.link_connected or not state.hardware_state_valid or
                not state.lidar_power_supported or
                not 0 <= age <= BASE_STATE_TIMEOUT or
                not 0 <= stamped_age <= BASE_STATE_TIMEOUT or
                not math.isfinite(state.telemetry_age) or
                not 0 <= state.telemetry_age + elapsed <= BASE_STATE_TIMEOUT or
                state.lidar_state not in ('READY', 'OFF') or
                (state.lidar_state == 'READY' and
                 (not math.isfinite(state.lidar_scan_age) or
                  not 0 <= state.lidar_scan_age + elapsed <= BASE_STATE_TIMEOUT))):
            self.get_logger().warn('LiDAR power requires fresh known commissioned state.')
            return
        if not self.lidar_power.service_is_ready():
            self.get_logger().warn('LiDAR power service is unavailable; repeat the chord to retry.')
            return
        request = SetLidarPower.Request()
        request.request_id = str(uuid4())
        request.enabled = state.lidar_state == 'OFF'
        self._lidar_in_flight = True
        try:
            future = self.lidar_power.call_async(request)
        except Exception as exc:  # noqa: BLE001 - never retry an ambiguous toggle
            self._lidar_in_flight = False
            self.get_logger().error(f'LiDAR power request failed: {exc}')
            return
        future.add_done_callback(self._lidar_power_done)

    def _lidar_power_done(self, future):
        self._lidar_in_flight = False
        try:
            response = future.result()
        except Exception as exc:  # noqa: BLE001 - no blind retry after lost result
            self.get_logger().error(f'LiDAR power result unavailable: {exc}')
            return
        if not response.accepted or not response.success:
            self.get_logger().warn(f'LiDAR power refused: {response.message}')
        else:
            self.get_logger().info(f'LiDAR power: {response.message}')

    def _edge(self, btns, i):
        return button_pressed(btns, i) and not button_pressed(self.prev_btns, i)

    def _navigation_status(self, message, name):
        evidence = self._nav_evidence[name]
        if evidence.status(message):
            # Positive evidence supersedes a request sent before that evidence.
            if evidence.future is not None:
                self.nav_cancels[name].remove_pending_request(evidence.future)
                evidence.future = None
            evidence.retry_at = float('-inf')
        if (self._takeover_generation and not self._takeover_pending and
                (self.active or self.was_pub) and
                not self._nav_evidence[name].complete):
            # A goal accepted across the cancel-all snapshot still needs cancel.
            self._begin_manual_takeover()
        self._finish_manual_takeover()

    def _begin_manual_takeover(self):
        # New objects fence late replies and terminal evidence from old presses.
        self._takeover_pending = True
        self._takeover_generation += 1
        for name, evidence in self._nav_evidence.items():
            if evidence.future is not None:
                self.nav_cancels[name].remove_pending_request(evidence.future)
        self._nav_evidence = {
            name: NavigationCancelEvidence(
                evidence.active | (evidence.required - evidence.terminal))
            for name, evidence in self._nav_evidence.items()}
        self._request_navigation_cancel()

    def _finish_manual_takeover(self):
        if self._takeover_pending and all(
                evidence.complete for evidence in self._nav_evidence.values()):
            self._takeover_pending = False
            self.get_logger().info('Both Nav2 navigation cancellations confirmed.')
            self._try_lidar_toggle()

    def _request_navigation_cancel(self):
        if not self._takeover_pending:
            return
        now = self.get_clock().now().nanoseconds / 1e9
        if self._last_cancel_at is not None and now < self._last_cancel_at:
            # A ROS clock rewind must not strand cancellation behind old time.
            for evidence in self._nav_evidence.values():
                evidence.retry_at = now
        self._last_cancel_at = now
        for name, evidence in self._nav_evidence.items():
            if evidence.accepted or now < evidence.retry_at:
                continue
            # Bound outstanding local requests even if a server never replies.
            # Superseded futures cannot provide evidence for the next attempt.
            if evidence.future is not None:
                self.nav_cancels[name].remove_pending_request(evidence.future)
                evidence.future = None
            evidence.retry_at = now + NAV_CANCEL_RETRY
            client = self.nav_cancels[name]
            if not client.service_is_ready():
                continue
            try:
                # Zero UUID/time is protocol cancel-all, never a motion request.
                evidence.requested = True
                future = client.call_async(CancelGoal.Request())
            except Exception as exc:  # noqa: BLE001 - retain zero hold
                self.get_logger().error(f'{name} cancel dispatch failed: {exc}')
                continue
            evidence.future = future
            future.add_done_callback(
                lambda result, name=name, evidence=evidence:
                self._navigation_cancel_done(result, name, evidence))

    def _navigation_cancel_done(self, future, name, evidence):
        if (self._nav_evidence[name] is not evidence or
                evidence.future is not future):
            return
        evidence.future = None
        try:
            evidence.cancel_reply(future.result())
        except Exception as exc:  # noqa: BLE001 - keep manual hold fail-closed
            self.get_logger().error(f'{name} cancel result unavailable: {exc}')
            return
        self._finish_manual_takeover()

    def joy_cb(self, m):
        b = m.buttons
        a = m.axes
        stamp_ns = m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec
        undock_active = self._manual_undock_active or bool(
            self._base_state is not None and getattr(self._base_state, 'undock_active', False))
        if undock_active or button_pressed(b, START_BUTTON):
            self._block_undock_input()
            return
        if self._undock_require_release:
            self._block_undock_input()
            now_ns = self.get_clock().now().nanoseconds
            if (stamp_ns > self._undock_input_after_ns
                    and 0 <= now_ns - stamp_ns <= int(JOY_TIMEOUT * 1e9)
                    and neutral_input(a, b)):
                self._undock_require_release = False
                self._lidar_chord.reset()
            return
        self._tuning_deadman_held = button_pressed(b, BTN_DEADMAN)
        if self._tuning_hold or self._tuning_require_release:
            self.active = False
            self.deadman_was_down = False
            self.lin_tgt = self.ang_tgt = self.lin_cmd = self.ang_cmd = 0.0
            if not self._tuning_hold and not self._tuning_deadman_held:
                self._tuning_require_release = False
            return
        now_ns = self.get_clock().now().nanoseconds
        now = now_ns / 1e9
        self._expire_joy(now_ns)
        stamp = m.header.stamp.sec + m.header.stamp.nanosec / 1e9
        if self._base_motion_blocked:
            return
        if self._joy_rearm_after_ns is not None:
            if (stamp_ns > self._joy_rearm_after_ns
                    and 0 <= now_ns - stamp_ns <= int(JOY_TIMEOUT * 1e9)
                    and neutral_input(a, b)):
                self._joy_rearm_after_ns = None
                self._joy_neutral_stamp_ns = stamp_ns
                self._last_joy = now
                self._lidar_chord.update(a, b, now=now, stamp=stamp)
            return
        if self._joy_neutral_stamp_ns is not None and stamp_ns <= self._joy_neutral_stamp_ns:
            self._suspend_joy(now_ns, reset_trims=False, immediate_zero=True)
            return
        self._last_joy = now
        toggle = self._lidar_chord.update(a, b, now=now, stamp=stamp)
        if not self._lidar_chord.all_pressed:
            self._lidar_toggle_pending = False
        if not self._lidar_chord.valid:
            self._suspend_joy(now_ns, reset_trims=False, immediate_zero=True)
            return
        if toggle:
            self._lidar_toggle_pending = not self._lidar_in_flight
        if self._lidar_chord.block_drive:
            self.lin_tgt = self.ang_tgt = self.lin_cmd = self.ang_cmd = 0.0

        # --- speed trim (edge-triggered, one step per press) ---
        changed = False
        if self._edge(b, BTN_LIN_UP):
            self._operator_linear_trim = True
            self.max_lin = adjust_trim(self.max_lin, self.lin_step, self.min_lin, self.lin_cap)
            changed = True
        if self._edge(b, BTN_LIN_DOWN):
            self._operator_linear_trim = True
            self.max_lin = adjust_trim(self.max_lin, -self.lin_step, self.min_lin, self.lin_cap)
            changed = True
        if self._edge(b, BTN_ANG_UP):
            self._operator_angular_trim = True
            self.max_ang = adjust_trim(self.max_ang, self.ang_step, self.min_ang, self.ang_cap)
            changed = True
        if self._edge(b, BTN_ANG_DOWN):
            self._operator_angular_trim = True
            self.max_ang = adjust_trim(self.max_ang, -self.ang_step, self.min_ang, self.ang_cap)
            changed = True
        if changed:
            self.get_logger().info(f'max_linear={self.max_lin} m/s   max_angular={self.max_ang} rad/s')
        self.prev_btns = list(b)

        # --- deadman ---
        deadman_down = button_pressed(b, BTN_DEADMAN)
        if rising_edge(deadman_down, self.deadman_was_down):
            self._begin_manual_takeover()
        self.deadman_was_down = deadman_down
        self.active = deadman_down
        self._try_lidar_toggle()
        if self._lidar_chord.block_drive:
            return
        if not self.active:
            self.lin_tgt = 0.0
            self.ang_tgt = 0.0
            return

        # --- direction: analog stick, fall back to D-pad if stick centered ---
        lin = apply_deadzone(axis_value(a, AX_LIN), self.deadzone) * LIN_SIGN
        ang = apply_deadzone(axis_value(a, AX_ANG), self.deadzone) * ANG_SIGN
        if lin == 0.0:
            lin = axis_value(a, AX_DPAD_LIN) * DPAD_LIN_SIGN
        if ang == 0.0:
            ang = axis_value(a, AX_DPAD_ANG) * DPAD_ANG_SIGN

        self.lin_tgt = max(-1.0, min(1.0, lin)) * self.max_lin
        self.ang_tgt = max(-1.0, min(1.0, ang)) * self.max_ang

    def tick(self):
        # Joy-loss safety: if /joy stopped arriving (controller unplugged or
        # joy_node died) while RB was held, drop the deadman and zero the target
        # so we ramp to a stop instead of republishing the last command forever.
        self._expire_joy(self.get_clock().now().nanoseconds)

        self._request_navigation_cancel()

        # Acceleration-limited ramp toward the target == smooth motion.
        self.lin_cmd = ramp_toward(
            self.lin_cmd, self.lin_tgt, self.accel_lin * self.dt)
        self.ang_cmd = ramp_toward(
            self.ang_cmd, self.ang_tgt, self.accel_ang * self.dt)
        moving = abs(self.lin_cmd) > 1e-3 or abs(self.ang_cmd) > 1e-3

        # Deadman evidence first so the last message of a drive tick stays Twist.
        # Evidence is real manual intent only (held deadman or still coasting);
        # the fail-closed _takeover_pending zero hold is not intent and must
        # not keep the bridge's manual bypass open.
        self.manual_pub.publish(Bool(data=bool(
            self.active or moving or (self._tuning_hold and self._tuning_deadman_held))))
        if self.active or moving or self._takeover_pending:
            # While RB held (manual control) OR still coasting to a stop, keep
            # publishing at a steady rate. A pending takeover adds a fail-closed
            # zero hold after release until Nav2 cancellation is confirmed.
            t = Twist()
            t.linear.x = float(self.lin_cmd)
            t.angular.z = float(self.ang_cmd)
            self.pub.publish(t)
            self.was_pub = True
        elif self.was_pub:
            # Fully stopped, RB released, and Nav2 canceled: one explicit zero,
            # then go silent. A new autonomous goal requires an explicit action.
            self.pub.publish(Twist())
            self.was_pub = False


def main(args=None):
    rclpy.init(args=args)
    node = JoyTeleop()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
