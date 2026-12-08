"""Static safety-contract tests for PatrolBot navigation configuration."""

import ast
import json
import math
import re
import stat
from pathlib import Path
import subprocess
import unittest
import xml.etree.ElementTree as ET

import yaml


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
LAUNCH_FILE = PACKAGE_ROOT / 'launch' / 'patrolbot_navigation_launch.py'
PARAMS_FILE = PACKAGE_ROOT / 'config' / 'nav2_params.yaml'
BRIDGE_FILE = PACKAGE_ROOT.parent / 'patrolbot_bridge' / 'patrolbot_bridge' / 'bridge_node.py'
UNDOCK_TURN_FILE = (
    PACKAGE_ROOT.parent / 'patrolbot_bridge' / 'patrolbot_bridge' /
    'undock_turn.py'
)
DOCK_MANAGER_FILE = (
    PACKAGE_ROOT.parent / 'patrolbot_dock_manager' /
    'patrolbot_dock_manager' / 'dock_manager.py'
)
DOCK_PLUGIN_FILE = (
    PACKAGE_ROOT.parent / 'patrolbot_docking_plugins' / 'src' /
    'patrolbot_charging_dock.cpp'
)
INTERFACES_ROOT = PACKAGE_ROOT.parent / 'patrolbot_interfaces'
LAUNCH_PACKAGE_ROOT = PACKAGE_ROOT.parent / 'patrolbot-launch'
REPOSITORY_ROOT = next(
    candidate for candidate in (
        PACKAGE_ROOT.parents[2], PACKAGE_ROOT.parents[1])
    if (candidate / 'docker' / 'Dockerfile').exists()
)
COMPOSE_FILE = REPOSITORY_ROOT / 'docker' / 'docker-compose.yml'
DOCKERFILE = REPOSITORY_ROOT / 'docker' / 'Dockerfile'
STATUS_FILE = REPOSITORY_ROOT / 'docker' / 'status.sh'
SOURCE_DIGEST_FILE = REPOSITORY_ROOT / 'docker' / 'source-tree-digest.sh'
SERVER_CANDIDATES = (
    PACKAGE_ROOT.parents[2] / 'hardware' / 'patrolbot_hw_server' /
    'patrolbot_server.cpp',
    PACKAGE_ROOT.parents[1] / 'hardware' / 'patrolbot_hw_server' /
    'patrolbot_server.cpp',
)
SERVER_FILE = next(path for path in SERVER_CANDIDATES if path.exists())
PROTOCOL_FILE = SERVER_FILE.with_name('protocol.cpp')
UNDOCK_FILE = SERVER_FILE.with_name('undock.cpp')
UNDOCK_PROFILE_FILE = SERVER_FILE.with_name('undock_profile.conf')
SERVER_SYSTEMD_ROOT = (
    REPOSITORY_ROOT / 'hardware' / 'patrolbot_hw_server' / 'systemd'
)
SERVER_UNIT_FILE = SERVER_SYSTEMD_ROOT / 'patrolbot-server.service'
SERVER_LOG_DROPIN_FILE = (
    SERVER_SYSTEMD_ROOT / 'patrolbot-server.service.d' / 'log.conf'
)
SERVER_JOURNALD_FILE = (
    SERVER_SYSTEMD_ROOT / 'journald.conf.d' / '90-patrolbot.conf'
)
SERVER_MAINTENANCE_ROOT = (
    REPOSITORY_ROOT / 'hardware' / 'patrolbot_hw_server' / 'maintenance'
)


def test_narrow_cleanup_keeps_shipped_manual_and_mux_paths():
    dependencies = {node.text for node in ET.parse(
        PACKAGE_ROOT / 'package.xml').findall('exec_depend')}
    assert {'joy', 'twist_mux'} <= dependencies
    assert not dependencies & {'slam_toolbox', 'teleop_twist_joy'}
    assert not (PACKAGE_ROOT / 'scripts/twist_mux.yaml').exists()
    assert (PACKAGE_ROOT / 'scripts/lms200_sanitizer.py').is_file()
    assert '  scripts\n' in (PACKAGE_ROOT / 'CMakeLists.txt').read_text()
    manual = (PACKAGE_ROOT / 'launch/manual_control.launch.py').read_text()
    assert "package='joy'" in manual
    assert "executable='patrolbot_joy_teleop.py'" in manual
    assert (PACKAGE_ROOT / 'scripts/patrolbot_joy_teleop.py').is_file()
    mux = ET.parse(LAUNCH_PACKAGE_ROOT / 'launch/mobile_base.xml').find(
        "node[@pkg='twist_mux']")
    assert mux.find('param').get('from') == (
        '$(find-pkg-share patrolbot-launch)/param/defaults/mux.yaml')
    final = yaml.safe_load((LAUNCH_PACKAGE_ROOT / 'param/defaults/mux.yaml').read_text())[
        'cmd_vel_mux']['ros__parameters']['topics']
    assert final['joy'] == {'topic': 'input/joy', 'priority': 8, 'timeout': 0.5}
    assert final['undock_turn'] == {
        'topic': 'input/undock_turn', 'priority': 9, 'timeout': 0.25}
    upstream = yaml.safe_load(PARAMS_FILE.read_text())['nav_command_mux'][
        'ros__parameters']['topics']
    assert upstream['docking'] == {
        'topic': 'input/docking', 'priority': 9, 'timeout': 0.25}
    assert "node.create_publisher(Twist, '/input/docking', 10)" in UNDOCK_TURN_FILE.read_text()


class SafetyContractTest(unittest.TestCase):
    """Protect incident-verified settings and command-path containment."""

    @classmethod
    def setUpClass(cls):
        cls.launch_text = LAUNCH_FILE.read_text(encoding='utf-8')
        cls.params = yaml.safe_load(PARAMS_FILE.read_text(encoding='utf-8'))

    def test_docking_server_is_not_launched_or_lifecycle_managed(self):
        self.assertNotIn('docking_server', self.launch_text)
        self.assertNotIn('opennav_docking', self.launch_text)

    def test_navigation_producers_are_arbitrated_before_smoothing(self):
        controller = "('cmd_vel', 'input/nav_controller')"
        behavior = "('cmd_vel', 'input/nav_behavior')"
        smoother = "('cmd_vel', 'cmd_vel_nav')"
        # Each producer is remapped in composed and non-composed modes. Only the
        # upstream mux may publish the shared pre-smoother topic.
        self.assertEqual(self.launch_text.count(controller), 2)
        self.assertEqual(self.launch_text.count(behavior), 2)
        self.assertEqual(self.launch_text.count(smoother), 2)
        self.assertIn("name='nav_command_mux'", self.launch_text)
        self.assertIn("('cmd_vel_out', 'cmd_vel_nav')", self.launch_text)

        mux = self.params['nav_command_mux']['ros__parameters']
        self.assertIs(mux['use_stamped'], False)
        self.assertEqual(mux['topics']['controller'], {
            'topic': 'input/nav_controller', 'timeout': 0.25, 'priority': 5})
        self.assertEqual(mux['topics']['behavior'], {
            'topic': 'input/nav_behavior', 'timeout': 0.25, 'priority': 7})
        self.assertEqual(mux['topics']['docking'], {
            'topic': 'input/docking', 'timeout': 0.25, 'priority': 9})

    def test_reconnect_safe_collision_monitor_setting_is_pinned(self):
        collision = self.params['collision_monitor']['ros__parameters']
        self.assertIs(collision['base_shift_correction'], False)

    def test_ordinary_path_following_baseline(self):
        controller = self.params['controller_server']['ros__parameters']
        follow_path = controller['FollowPath']
        self.assertEqual(follow_path['desired_linear_vel'], 0.22)
        self.assertIs(follow_path['allow_reversing'], False)
        self.assertEqual(follow_path['rotate_to_heading_angular_vel'], 0.90)
        cap = 'patrolbot_output_cap'
        self.assertIs(follow_path.get(cap, {}).get('enabled', False), False)
        self.assertIs(follow_path.get(f'{cap}.enabled', False), False)
        self.assertIs(controller.get(f'FollowPath.{cap}.enabled', False), False)

    def test_collision_monitor_filters_nav_commands_before_final_smoothing(self):
        collision = self.params['collision_monitor']['ros__parameters']
        final_params = yaml.safe_load((
            LAUNCH_PACKAGE_ROOT / 'param/defaults/mux.yaml').read_text())[
                'cmd_vel_mux']['ros__parameters']
        self.assertEqual(collision['cmd_vel_in_topic'], 'cmd_vel_smoothed')
        self.assertEqual(collision['cmd_vel_out_topic'], 'input/navi')
        self.assertEqual(final_params['topics']['navigation']['topic'],
                         collision['cmd_vel_out_topic'])
        self.assertIs(collision['enable_stamped_cmd_vel'], False)
        final_node = ET.parse(LAUNCH_PACKAGE_ROOT / 'launch/smoother.xml').find(
            "node[@name='teleop_velocity_smoother']")
        self.assertEqual(
            {remap.get('from'): remap.get('to') for remap in final_node.findall('remap')},
            {'/cmd_vel': '/cmd_vel_out', 'cmd_vel_smoothed': 'cmd_vel'})

    def test_nav_smoother_has_a_separate_open_loop_envelope(self):
        smoother = self.params['velocity_smoother']['ros__parameters']
        self.assertEqual(smoother['feedback'], 'OPEN_LOOP')
        self.assertEqual(smoother['smoothing_frequency'], 20.0)
        self.assertEqual(smoother['max_velocity'], [0.26, 0.0, 1.0])
        self.assertEqual(smoother['min_velocity'], [-0.26, 0.0, -1.0])
        self.assertEqual(smoother['max_accel'], [2.5, 0.0, 3.2])
        self.assertEqual(smoother['max_decel'], [-2.5, 0.0, -3.2])

    def test_costmap_freshness_is_separate_from_unknown_cell_policy(self):
        planner = self.params['planner_server']['ros__parameters']['GridBased']
        self.assertIs(planner['allow_unknown'], True)
        for name in ('local_costmap', 'global_costmap'):
            with self.subTest(costmap=name):
                costmap = self.params[name][name]['ros__parameters']
                # Jazzy defaults to treating unknown cells as free. This is
                # not permission to move on stale/missing sensor evidence.
                self.assertIs(costmap.get('track_unknown_space', False), False)
                scan = costmap['obstacle_layer']['scan']
                self.assertEqual(scan['topic'], '/scan')
                self.assertEqual(scan['expected_update_rate'], 0.5)

    def test_undock_spin_matches_hardware_turn_cap(self):
        behavior = self.params['behavior_server']['ros__parameters']
        self.assertEqual(behavior['max_rotational_vel'], 0.7)

    def test_rpp_internal_collision_check_stays_disabled(self):
        follow_path = self.params['controller_server']['ros__parameters']['FollowPath']
        self.assertIs(follow_path['use_collision_detection'], False)

    def test_inflation_cost_scaling_stays_deployed_float(self):
        local = self.params['local_costmap']['local_costmap']['ros__parameters']
        global_ = self.params['global_costmap']['global_costmap']['ros__parameters']
        for config in (local, global_):
            value = config['inflation_layer']['cost_scaling_factor']
            self.assertIsInstance(value, float)
            self.assertEqual(value, 3.0)

    def test_close_range_scan_filter_remains_pinned(self):
        bridge_text = BRIDGE_FILE.read_text(encoding='utf-8')
        self.assertIn('SCAN_RANGE_MIN = 0.10', bridge_text)

    def test_near_field_candidate_is_disabled_and_not_a_safety_source(self):
        bridge_text = BRIDGE_FILE.read_text(encoding='utf-8')
        self.assertIn(
            "'publish_unfiltered_scan_candidate', False", bridge_text)
        collision = self.params['collision_monitor']['ros__parameters']
        self.assertNotIn(
            '/scan_unfiltered_candidate', yaml.safe_dump(collision))

    def test_battery_diagnostic_uses_ros_byte_constants(self):
        bridge_text = BRIDGE_FILE.read_text(encoding='utf-8')
        for level in (
                'DiagnosticStatus.OK',
                'DiagnosticStatus.WARN',
                'DiagnosticStatus.ERROR'):
            self.assertIn(level, bridge_text)

    def test_amcl_never_claims_map_origin_automatically(self):
        amcl = self.params['amcl']['ros__parameters']
        self.assertIs(amcl['set_initial_pose'], False)
        self.assertIs(amcl['always_reset_initial_pose'], False)

    def test_amcl_recovery_and_bounded_update_policy_are_pinned(self):
        amcl = self.params['amcl']['ros__parameters']
        # 20261014 jump-limit: recovery injection stays disabled.
        self.assertEqual(amcl['recovery_alpha_slow'], 0.0)
        self.assertEqual(amcl['recovery_alpha_fast'], 0.0)
        self.assertEqual(amcl['resample_interval'], 1)
        self.assertEqual(amcl['robot_model_type'], (
            'nav2_amcl::DifferentialMotionModel'))
        self.assertEqual(
            {name: amcl[name] for name in (
                'alpha1', 'alpha2', 'alpha3', 'alpha4', 'alpha5')},
            {
                'alpha1': 0.05,
                'alpha2': 0.05,
                'alpha3': 0.05,
                'alpha4': 0.05,
                'alpha5': 0.0,
            })
        self.assertEqual(
            {name: amcl[name] for name in (
                'beam_skip_distance', 'beam_skip_error_threshold',
                'beam_skip_threshold', 'do_beamskip',
                'laser_likelihood_max_dist', 'laser_max_range',
                'laser_min_range', 'laser_model_type', 'sigma_hit',
                'z_hit', 'z_max', 'z_rand', 'z_short')},
            {
                'beam_skip_distance': 0.5,
                'beam_skip_error_threshold': 0.9,
                'beam_skip_threshold': 0.3,
                'do_beamskip': True,
                'laser_likelihood_max_dist': 2.0,
                'laser_max_range': -1.0,
                'laser_min_range': -1.0,
                'laser_model_type': 'likelihood_field_prob',
                'sigma_hit': 0.2,
                'z_hit': 0.5,
                'z_max': 0.0,
                'z_rand': 0.5,
                'z_short': 0.0,
            })
        self.assertEqual(amcl['max_beams'], 60)
        self.assertEqual(amcl['min_particles'], 1000)
        self.assertEqual(amcl['max_particles'], 4000)

        manager = self.params[
            'patrolbot_dock_manager']['ros__parameters']
        self.assertEqual(manager['localization_update_max_attempts'], 5)
        self.assertNotIn('docked_localization_refresh_period', manager)
        manager_source = DOCK_MANAGER_FILE.read_text(encoding='utf-8')
        self.assertNotIn('docked_localization_refresh_period', manager_source)
        self.assertNotIn('_docked_localization_refresh', manager_source)

    def test_guarded_undock_uses_the_commissioned_main_charger_pose(self):
        manager = self.params['patrolbot_dock_manager']['ros__parameters']
        self.assertIs(manager['dock_pose_configured'], True)
        self.assertEqual(manager['dock_id'], 'main_charger')
        self.assertAlmostEqual(manager['dock_pose_x'], 100.37)
        self.assertAlmostEqual(manager['dock_pose_y'], 126.63)
        self.assertAlmostEqual(manager['dock_pose_yaw'], -1.842)
        self.assertEqual(manager['sensor_timeout'], 0.5)
        self.assertAlmostEqual(manager['undock_turn_yaw'], math.pi)
        self.assertEqual(manager['spin_timeout'], 20.0)
        self.assertEqual(manager['dock_pose_initialization_timeout'], 5.0)
        # Requested of the SBC. undock_reverse_speed is a measured hardware
        # ceiling: at 0.20 m/s the base re-latched charge and cut the motors
        # 0.24 m into the reverse.
        self.assertEqual(manager['undock_clearance_distance'], 0.53)
        self.assertEqual(manager['undock_reverse_speed'], 0.10)
        self.assertEqual(manager['undock_max_duration'], 45.0)
        # The timed authorization design is gone, not merely unused.
        for retired in (
                'dock_departure_charge_grace', 'operator_motor_window',
                'backup_timeout', 'allow_front_bumper_at_dock'):
            self.assertNotIn(retired, manager)

    def test_measured_bumper_masks_are_loaded_by_compose(self):
        bridge = yaml.safe_load((
            PACKAGE_ROOT.parent / 'patrolbot_bridge' / 'config' /
            'bridge_params.yaml').read_text(encoding='utf-8'))[
                'patrolbot_bridge']['ros__parameters']
        self.assertIs(bridge['bumpers_mapped'], True)
        self.assertEqual(bridge['front_bumper_mask'], 0x7e00)
        self.assertEqual(bridge['rear_bumper_mask'], 0x007e)
        compose = yaml.safe_load((
            REPOSITORY_ROOT / 'docker' /
            'docker-compose.yml').read_text(encoding='utf-8'))
        bridge_command = compose['services']['bridge']['command']
        self.assertIn('--params-file', bridge_command)
        self.assertIn(
            '/opt/patrolbot_ws/src/patrolbot_bridge/config/bridge_params.yaml',
            bridge_command)

    def test_joystick_survives_a_usb_replug_without_a_container_restart(self):
        """joy_node must re-detect the pad after an unplug/replug.

        joy 3.3.0 does implement hotplug, but SDL discovers devices through a
        libudev netlink monitor. The container has no /run/udev, so libudev
        never subscribes to a multicast group -- its uevent sockets sit at
        Groups=00000000 while host udevd broadcasts on group 2. No event ever
        arrives, so joy_node enumerates once at startup and is blind forever
        after. Disabling udev forces SDL's polling fallback, which rescans
        /dev/input directly. Both halves are load-bearing: the bind mount
        publishes the new device node into the container, and the polling
        fallback is what notices it.
        """
        compose = yaml.safe_load(COMPOSE_FILE.read_text(encoding='utf-8'))
        navigation = compose['services']['bringup']
        self.assertEqual(
            navigation['environment']['SDL_JOYSTICK_DISABLE_UDEV'], '1')
        self.assertIn('/dev/input:/dev/input:rw', navigation['volumes'])

    def test_rumble_permissions_are_scoped_to_manual_bringup(self):
        compose = yaml.safe_load(COMPOSE_FILE.read_text(encoding='utf-8'))
        navigation = compose['services']['bringup']
        self.assertIn('/dev/input:/dev/input:rw', navigation['volumes'])
        self.assertEqual(navigation['device_cgroup_rules'], ['c 13:* rw'])
        self.assertNotIn('gimbal', compose['services'])
        for name, service in compose['services'].items():
            if name != 'bringup':
                self.assertNotIn('c 13:* rw', service.get('device_cgroup_rules', []))

    def test_controller_feedback_can_only_publish_rumble(self):
        notifier_path = (
            PACKAGE_ROOT / 'scripts' /
            'patrolbot_controller_feedback.py')
        notifier = notifier_path.read_text(encoding='utf-8')
        tree = ast.parse(notifier)
        calls = [node for node in ast.walk(tree) if isinstance(node, ast.Call)]

        publishers = [
            call for call in calls
            if isinstance(call.func, ast.Attribute)
            and call.func.attr == 'create_publisher'
        ]
        self.assertEqual(len(publishers), 1)
        publisher = publishers[0]
        self.assertEqual(publisher.args[0].id, 'JoyFeedback')
        self.assertEqual(publisher.args[1].value, '/joy/set_feedback')

        forbidden_calls = {
            'create_client', 'create_service', 'ActionClient',
            'ActionServer', 'send_goal_async',
        }
        called_names = set()
        for call in calls:
            if isinstance(call.func, ast.Attribute):
                called_names.add(call.func.attr)
            elif isinstance(call.func, ast.Name):
                called_names.add(call.func.id)
        self.assertFalse(forbidden_calls & called_names)
        self.assertNotIn('Twist()', notifier)
        self.assertNotIn("'/patrolbot/motor_enable'", notifier)
        self.assertIn('message.id = 0', notifier)
        self.assertIn('JoyFeedback.TYPE_RUMBLE', notifier)
        self.assertIn('SignalHandlerOptions.NO', notifier)
        self.assertIn('node.stop_feedback()', notifier)
        self.assertTrue(
            notifier_path.stat().st_mode & stat.S_IXUSR,
            'launchable ROS scripts must retain their executable mode when '
            'the image uses colcon --symlink-install')

    def test_controller_feedback_defaults_and_launch_are_pinned(self):
        config = self.params[
            'patrolbot_controller_feedback']['ros__parameters']
        self.assertEqual(config, {
            'intensity': 1.0,
            'event_pulse': 0.6,
            'retry_pulse': 0.35,
            'retry_interval': 1.5,
            'startup_grace': 2.0,
            'joystick_timeout': 0.4,
            'deadzone': 0.12,
        })
        bringup = (
            PACKAGE_ROOT / 'launch' /
            'manual_control.launch.py').read_text(encoding='utf-8')
        self.assertIn("executable='patrolbot_controller_feedback.py'", bringup)
        self.assertIn("name='patrolbot_controller_feedback'", bringup)
        notifier = (
            PACKAGE_ROOT / 'scripts' /
            'patrolbot_controller_feedback.py').read_text(encoding='utf-8')
        self.assertIn('FloatingPointRange', notifier)
        for name in config:
            self.assertIn(f"'{name}'", notifier)

    def test_system_watchdog_enforces_power_and_hardware_state(self):
        watchdog = (
            PACKAGE_ROOT / 'scripts' /
            'patrolbot_safety_watchdog.py').read_text(encoding='utf-8')
        self.assertIn("'battery_stop_voltage', 23.0", watchdog)
        self.assertIn("'stop_on_faults', True", watchdog)
        self.assertIn("'stop_on_estop', True", watchdog)
        self.assertIn("'bumper_enforcement_enabled', False", watchdog)
        self.assertIn("'/patrolbot/base_state'", watchdog)
        self.assertIn("'/cmd_vel_out'", watchdog)
        config = self.params['patrolbot_safety_watchdog']['ros__parameters']
        self.assertEqual(config['battery_stop_voltage'], 23.0)
        self.assertEqual(config['scan_timeout'], 0.5)
        self.assertEqual(config['odom_timeout'], 0.5)
        self.assertEqual(config['base_state_timeout'], 0.75)
        self.assertEqual(config['battery_timeout'], 1.0)
        self.assertIs(config['stop_on_faults'], True)
        self.assertIs(config['stop_on_estop'], True)
        self.assertIs(config['bumper_enforcement_enabled'], False)

    def test_navigation_smoother_has_no_ignored_topic_parameter(self):
        smoother = self.params['velocity_smoother']['ros__parameters']
        self.assertNotIn('cmd_vel_topic', smoother)
        self.assertIs(smoother['enable_stamped_cmd_vel'], False)
        self.assertEqual(smoother['velocity_timeout'], 1.0)

    def test_teleop_smoother_uses_only_declared_jazzy_parameters(self):
        smoother = yaml.safe_load((
            LAUNCH_PACKAGE_ROOT / 'param' / 'defaults' /
            'smoother.yaml').read_text(encoding='utf-8'))[
                'teleop_velocity_smoother']['ros__parameters']
        obsolete = {
            'speed_lim_v', 'speed_lim_w', 'accel_lim_v', 'accel_lim_w',
            'frequency', 'decel_factor', 'robot_feedback'}
        self.assertFalse(obsolete & smoother.keys())
        self.assertEqual(smoother['feedback'], 'OPEN_LOOP')
        self.assertEqual(smoother['smoothing_frequency'], 20.0)
        self.assertEqual(smoother['max_velocity'], [0.30, 0.0, 0.7])
        self.assertEqual(smoother['min_velocity'], [-0.30, 0.0, -0.7])
        self.assertEqual(smoother['max_accel'], [1.0, 0.0, 1.5])
        self.assertEqual(smoother['max_decel'], [-1.4, 0.0, -2.0])
        self.assertEqual(smoother['velocity_timeout'], 0.5)
        self.assertIs(smoother['enable_stamped_cmd_vel'], False)

    def test_manual_linear_caps_match_the_sbc_drive_contract(self):
        teleop = (
            PACKAGE_ROOT / 'scripts' /
            'patrolbot_joy_teleop.py').read_text(encoding='utf-8')
        smoother = yaml.safe_load((
            LAUNCH_PACKAGE_ROOT / 'param' / 'defaults' /
            'smoother.yaml').read_text(encoding='utf-8'))[
                'teleop_velocity_smoother']['ros__parameters']
        protocol = PROTOCOL_FILE.read_text(encoding='utf-8')
        self.assertIn(
            "self.declare_parameter('max_linear', 0.30)", teleop)
        self.assertIn(
            "self.declare_parameter('max_linear_cap', 0.30)", teleop)
        for direction, limit_key, sign in (
            ('Forward', 'max_velocity', 1), ('Reverse', 'min_velocity', -1)
        ):
            with self.subTest(direction=direction):
                match = re.search(
                    rf'constexpr double kNormalDrive{direction}LimitMps = ([0-9.]+);', protocol)
                self.assertIsNotNone(match)
                self.assertEqual(smoother[limit_key][0], sign * float(match.group(1)))
        self.assertIn(
            '*"[0.3, 0.0, 0.7]"*',
            STATUS_FILE.read_text(encoding='utf-8'))

    def test_empty_mobile_base_component_container_is_removed(self):
        mobile_base = (
            LAUNCH_PACKAGE_ROOT / 'launch' /
            'mobile_base.xml').read_text(encoding='utf-8')
        self.assertNotIn('component_container', mobile_base)
        self.assertNotIn('mobile_base_nodelet_manager', mobile_base)
        self.assertIn('exec="twist_mux"', mobile_base)

    def test_dds_discovery_matches_one_yaml_policy_in_every_container(self):
        compose = yaml.safe_load(COMPOSE_FILE.read_text(encoding='utf-8'))
        expected = compose['x-patrolbot-config']['ros_discovery_range']
        self.assertEqual(expected, 'LOCALHOST')
        self.assertEqual(
            compose['x-common']['environment'][
                'ROS_AUTOMATIC_DISCOVERY_RANGE'], expected)
        for service in ('bringup', 'bridge', 'web-bridge',
                        'navigation'):
            self.assertEqual(
                compose['services'][service]['environment'][
                    'ROS_AUTOMATIC_DISCOVERY_RANGE'], expected)
        status = STATUS_FILE.read_text(encoding='utf-8')
        self.assertIn('consistent LOCALHOST or SUBNET policy', status)

    def test_optional_dashboard_profile_does_not_block_core_compose(self):
        compose = yaml.safe_load(COMPOSE_FILE.read_text(encoding='utf-8'))
        web_bridge = compose['services']['web-bridge']
        self.assertEqual(
            web_bridge['environment']['WEB_BRIDGE_SERVER_URL'],
            '${WEB_BRIDGE_SERVER_URL:-}')
        self.assertEqual(
            web_bridge['environment']['WEB_BRIDGE_TOKEN'],
            '${WEB_BRIDGE_TOKEN:-}')
        self.assertEqual(
            web_bridge['environment']['WEB_BRIDGE_ENABLE_COMMANDS'],
            '${WEB_BRIDGE_ENABLE_COMMANDS:-0}')
        command = web_bridge['command'][0]
        self.assertIn(
            '$${WEB_BRIDGE_SERVER_URL:?set WEB_BRIDGE_SERVER_URL', command)
        self.assertIn('$${WEB_BRIDGE_TOKEN:?set WEB_BRIDGE_TOKEN', command)
        self.assertIn('$$PYTHONPATH', command)

    def test_image_provenance_digest_is_build_and_runtime_enforced(self):
        dockerfile = DOCKERFILE.read_text(encoding='utf-8')
        compose = COMPOSE_FILE.read_text(encoding='utf-8')
        status = STATUS_FILE.read_text(encoding='utf-8')
        self.assertIn('ARG PATROLBOT_SOURCE_SHA256=unknown', dockerfile)
        self.assertIn('io.patrolbot.source-tree-sha256', dockerfile)
        self.assertIn('PATROLBOT_SOURCE_SHA256:', compose)
        self.assertIn('image must match deployed source', status)
        digest = subprocess.run(
            [str(SOURCE_DIGEST_FILE), str(REPOSITORY_ROOT)],
            check=True, capture_output=True, text=True).stdout.strip()
        self.assertEqual(len(digest), 64)
        self.assertTrue(all(character in '0123456789abcdef' for character in digest))

    def test_joystick_unavailability_is_a_readiness_failure(self):
        status = STATUS_FILE.read_text(encoding='utf-8')
        self.assertIn('/dev/input/js0', status)
        self.assertIn('joystick receiver absent', status)

    def test_joystick_takeover_cancels_navigation_and_fails_closed(self):
        teleop = (
            PACKAGE_ROOT / 'scripts' /
            'patrolbot_joy_teleop.py').read_text(encoding='utf-8')
        bringup = (
            PACKAGE_ROOT / 'launch' /
            'manual_control.launch.py').read_text(encoding='utf-8')
        mux = yaml.safe_load((
            LAUNCH_PACKAGE_ROOT / 'param' / 'defaults' /
            'mux.yaml').read_text(encoding='utf-8'))[
                'cmd_vel_mux']['ros__parameters']

        self.assertIn(
            "'/navigate_to_pose/_action/cancel_goal'", teleop)
        self.assertIn('CancelGoal.Request()', teleop)
        self.assertIn('self.active or moving or self._takeover_pending', teleop)
        self.assertIn("'device_id': 0", bringup)
        self.assertIn("'autorepeat_rate': 20.", bringup)
        self.assertIn("'sticky_buttons': False", bringup)
        self.assertEqual(mux['topics']['joy'], {
            'topic': 'input/joy', 'timeout': 0.5, 'priority': 8})

    def test_nav_goal_capture_is_bounded_and_read_only(self):
        capture = (
            PACKAGE_ROOT / 'scripts' /
            'capture_nav_command_path.py').read_text(encoding='utf-8')
        wrapper = (
            REPOSITORY_ROOT / 'docker' /
            'capture-nav-goal.sh').read_text(encoding='utf-8')
        for forbidden in (
                'create_publisher(', 'create_client(', 'ActionClient('):
            self.assertNotIn(forbidden, capture)
        self.assertIn("'--duration'", capture)
        self.assertIn('arguments.duration <= 120.0', capture)
        self.assertIn('timeout --signal=INT --kill-after=2', wrapper)
        self.assertIn("grep -q '[r]os2 topic hz'", wrapper)

    def test_operator_pose_initialization_and_readiness_are_typed(self):
        manager_text = DOCK_MANAGER_FILE.read_text(encoding='utf-8')
        service_text = (INTERFACES_ROOT / 'srv' /
                        'InitializeDockPose.srv').read_text(encoding='utf-8')
        readiness_text = (INTERFACES_ROOT / 'msg' /
                          'DockReadiness.msg').read_text(encoding='utf-8')
        self.assertIn("'/patrolbot/initialize_dock_pose'", manager_text)
        self.assertIn("'/initialpose'", manager_text)
        self.assertIn('operator_authorized', service_text)
        self.assertIn('ready_for_undock', readiness_text)
        self.assertIn('blocking_reason', readiness_text)

    def test_dock_manager_never_publishes_velocity_directly(self):
        manager_text = DOCK_MANAGER_FILE.read_text(encoding='utf-8')
        tree = ast.parse(manager_text)
        calls = [node for node in ast.walk(tree) if isinstance(node, ast.Call)]
        # Inspect the calls, not their whitespace: formatting must not weaken
        # the no-direct-velocity-publisher or SBC-delegation contracts.
        self.assertFalse(any(
            isinstance(call.func, ast.Attribute)
            and call.func.attr == 'create_publisher'
            and call.args and isinstance(call.args[0], ast.Name)
            and call.args[0].id == 'Twist'
            for call in calls))
        self.assertNotIn("'/cmd_vel'", manager_text.split(
            'def _refresh_command_path', 1)[0])
        # Contact separation is delegated to the SBC, not driven from here.
        self.assertTrue(any(
            isinstance(call.func, ast.Name) and call.func.id == 'ActionClient'
            and len(call.args) >= 3
            and isinstance(call.args[1], ast.Name)
            and call.args[1].id == 'HardwareUndock'
            and isinstance(call.args[2], ast.Constant)
            and call.args[2].value == '/patrolbot/hardware_undock'
            for call in calls))
        # Foreign BackUp goals are still watched for, so a stray Nav2 recovery
        # counts as another action being active.
        self.assertTrue(any(
            isinstance(node, (ast.List, ast.Tuple))
            and {'assisted_teleop', 'backup'} <= {
                item.value for item in node.elts
                if isinstance(item, ast.Constant) and isinstance(item.value, str)}
            for node in ast.walk(tree)))

    def test_runtime_command_path_contract_covers_every_stage(self):
        manager_text = DOCK_MANAGER_FILE.read_text(encoding='utf-8')
        for topic in (
                '/input/nav_controller', '/input/nav_behavior',
                '/input/docking', '/cmd_vel_nav', '/cmd_vel_smoothed',
                '/input/navi', '/cmd_vel_out', '/cmd_vel'):
            self.assertIn(f"'{topic}'", manager_text)

    def test_cancel_stops_backup_and_requires_zero_velocity_confirmation(self):
        manager_text = DOCK_MANAGER_FILE.read_text(encoding='utf-8')
        # Cancel stops the hardware undock chain at the manager (the reverse
        # goal, then the bridge-owned turn child), and the turn still ends
        # only after a confirmed stop.
        self.assertIn('hardware_goal.cancel_goal_async()', manager_text)
        self.assertIn('child.cancel_goal_async()', manager_text)
        self.assertIn('_wait_for_odom_zero(1.5)', manager_text)
        self.assertIn('goal_handle.is_cancel_requested', manager_text)

    def test_disconnect_path_stops_base_and_cannot_replay_old_velocity(self):
        server_text = SERVER_FILE.read_text(encoding='utf-8')
        disconnect = server_text.split(
            'while (robot.isRunning() && client_connected)', 1)[1]
        disconnect = disconnect.split(
            'ArLog::log(ArLog::Normal,\n'
            '               "Pi disconnected;', 1)[0]
        self.assertIn('robot.setVel(0);', disconnect)
        self.assertIn('robot.setRotVel(0);', disconnect)
        self.assertIn('robot.stop();', disconnect)
        self.assertNotIn('lastCommand', server_text)
        self.assertNotIn('lastVelocity', server_text)

    def test_hardware_controls_cannot_enable_or_move_as_a_drive_side_effect(self):
        server_text = SERVER_FILE.read_text(encoding='utf-8')
        protocol_text = PROTOCOL_FILE.read_text(encoding='utf-8')
        # Exactly two call sites, both deliberate: the explicit MOTOR_ENABLE
        # command, and the undock state machine's edge-triggered effect. DRIVE
        # and startup never enable the motors.
        self.assertEqual(server_text.count('robot->enableMotors();'), 2)
        self.assertIn('EFFECT_ENABLE_MOTORS', server_text)
        drive_branch = server_text.split(
            'if (command.type == patrolbot::COMMAND_DRIVE)', 1)[1]
        drive_branch = drive_branch.split(
            '} else if (command.type == patrolbot::COMMAND_UNDOCK)', 1)[0]
        self.assertNotIn('enableMotors', drive_branch)
        self.assertIn('COMMAND_MOTOR_ENABLE', server_text)
        release_branch = server_text.split(
            'if (command.type == patrolbot::COMMAND_CHARGE_RELEASE)', 1)[1]
        release_branch = release_branch.split(
            '} else if (command.type == patrolbot::COMMAND_MOTOR_ENABLE)', 1)[0]
        self.assertIn('comInt(kUarcsChargeCommand, 0)', release_branch)
        self.assertIn('disableMotors()', release_branch)
        self.assertLess(
            release_branch.index('disableMotors()'),
            release_branch.index('comInt(kUarcsChargeCommand, 0)'))
        self.assertNotIn('setVel(', release_branch)
        self.assertNotIn('setRotVel(', release_branch)
        self.assertNotIn('enableMotors()', release_branch)
        self.assertNotIn('motors_must_be_disabled_for_release', server_text)
        self.assertIn('patrolbot::classifyDrive(', server_text)

    def test_timed_departure_authorization_is_gone_from_the_sbc(self):
        """No timeout may authorize an ordinary DRIVE any more."""
        texts = {
            'server': SERVER_FILE.read_text(encoding='utf-8'),
            'protocol': PROTOCOL_FILE.read_text(encoding='utf-8'),
            'undock': UNDOCK_FILE.read_text(encoding='utf-8'),
        }
        for name, text in texts.items():
            for retired in (
                    'DepartureAuthorization', 'kDockDepartureWindowMs',
                    'kDockTurnWindowMs', 'kReleaseToEnableWindowMs',
                    'DRIVE_ALLOWED_DOCK_DEPARTURE', 'DRIVE_ALLOWED_DOCK_TURN',
                    'motorEnableChargeAllowed'):
                self.assertNotIn(retired, text, f'{retired} still in {name}')
        # The drive gate takes a proven dock state, not a charge level.
        self.assertIn('DockPhysicalState dock_state', texts['protocol'])
        self.assertIn('DOCK_CLEAR_CONFIRMED', texts['protocol'])

    def test_sbc_rotation_requires_explicit_manual_variant(self):
        """Normal UNDOCK remains reverse-only; manual mode owns its local turn."""
        undock_text = UNDOCK_FILE.read_text(encoding='utf-8')
        self.assertNotIn('setRotVel', undock_text)
        self.assertIn('if (config_.manual_mode)', undock_text)
        self.assertIn('enterPhase(UNDOCK_PHASE_MANUAL_TURN, now)', undock_text)
        self.assertIn('out->commanded_angular = 0.0;', undock_text)
        server_text = SERVER_FILE.read_text(encoding='utf-8')
        self.assertIn('robot.setRotVel(out.commanded_angular * 180.0 / M_PI)', server_text)
        self.assertIn('config.manual_mode = command.manual_mode', server_text)

    def test_sbc_undock_keeps_reversing_when_charge_reasserts_healthily(self):
        """Stopping on every re-latch lets the contacts settle back in."""
        undock_text = UNDOCK_FILE.read_text(encoding='utf-8')
        backing = undock_text.split('case UNDOCK_PHASE_BACKING_OUT:', 1)[1]
        backing = backing.split('case UNDOCK_PHASE_VERIFYING_CLEARANCE:', 1)[0]
        # Recovery is entered on interrupted motion, never on charge state.
        self.assertIn('if (!inputs.motors_enabled)', backing)
        self.assertIn('no_motion_after_reverse_command', backing)
        self.assertIn('charge_resend_min_ms', backing)

    def test_sbc_undock_completion_is_projected_displacement(self):
        """Forward or sideways motion must never count as progress."""
        undock_text = UNDOCK_FILE.read_text(encoding='utf-8')
        self.assertIn(
            'out->reverse_progress_m = -(dx * cos_yaw + dy * sin_yaw);',
            undock_text)
        self.assertIn('lateral_error_m', undock_text)
        self.assertIn('heading_error_rad', undock_text)
        self.assertIn('forward_motion_detected', undock_text)

    def test_successful_undock_leaves_the_motors_live_for_nav2(self):
        """A handoff with motors down would strand the robot."""
        undock_text = UNDOCK_FILE.read_text(encoding='utf-8')
        handoff = undock_text.split('case UNDOCK_PHASE_HANDOFF_READY:', 1)[1]
        handoff = handoff.split('case UNDOCK_PHASE_STOPPING:', 1)[0]
        self.assertNotIn('EFFECT_DISABLE_MOTORS', handoff)
        self.assertIn('confirmClear', handoff)
        stopping = undock_text.split('case UNDOCK_PHASE_STOPPING:', 1)[1]
        # Failure and cancellation always stop AND disable.
        self.assertIn('EFFECT_DISABLE_MOTORS', stopping)
        self.assertIn('faultStop', stopping)

    def test_undock_hardware_profile_matches_what_was_measured(self):
        """Every value carries provenance from the 2026-07-29 commissioning."""
        profile = UNDOCK_PROFILE_FILE.read_text(encoding='utf-8')
        # Bumpers: 6+6 regression, each bit observed individually.
        self.assertIn('bumper_mapping_valid = 1', profile)
        self.assertIn('front_bumper_mask = 0x7e00', profile)
        self.assertIn('rear_bumper_mask = 0x007e', profile)
        # Rear sonar: only 11, 12 and 13 report on this robot. Index 10 is
        # dead; listing it would make all_required_sensors_fresh permanently
        # false and refuse every undock.
        self.assertIn('rear_sonar_mapping_valid = 1', profile)
        self.assertIn('rear_sonar_indices = 11,12,13', profile)
        self.assertNotIn('rear_sonar_indices = 4,5,6,7', profile)
        # E-stop is the physical button (SIP flags bit 5), not a charge
        # interlock.
        self.assertIn('estop_semantics_valid = 1', profile)
        # Critical faults are an explicit mask, never "any nonzero".
        self.assertIn('critical_fault_mask = 0x8304', profile)

    def test_release_window_covers_the_measured_charger_latency(self):
        """CHARGE 0 took 3552 ms to act; a shorter window fails every undock."""
        profile = UNDOCK_PROFILE_FILE.read_text(encoding='utf-8')
        match = re.search(r'^release_observe_ms\s*=\s*(\d+)', profile,
                          re.MULTILINE)
        self.assertIsNotNone(match, 'release_observe_ms must be set')
        self.assertGreaterEqual(
            int(match.group(1)), 4000,
            'release_observe_ms must exceed the measured 3552 ms release '
            'latency with margin; 300 ms burned every retry before the '
            'charger let go')

    def test_independent_lease_watchdog_supervises_the_undock_loop(self):
        """An in-loop timeout cannot help if the loop itself stops."""
        server_text = SERVER_FILE.read_text(encoding='utf-8')
        self.assertIn('class UndockLeaseWatchdog : public ArASyncTask',
                      server_text)
        watchdog = server_text.split('virtual void* runThread(void*)', 1)[1]
        watchdog = watchdog.split('ArUtil::sleep(50);', 1)[0]
        self.assertIn('robot_->setVel(0);', watchdog)
        self.assertIn('robot_->disableMotors();', watchdog)

    def test_pi_no_longer_uses_backup_to_leave_the_dock(self):
        manager_text = DOCK_MANAGER_FILE.read_text(encoding='utf-8')
        self.assertNotIn('BackUp.Goal()', manager_text)
        self.assertNotIn('_backup_client', manager_text)
        self.assertNotIn('reverse_failures', manager_text)
        self.assertNotIn('allow_transient_dock_charge', manager_text)
        self.assertIn('HardwareUndock', manager_text)
        # The turn is bridge-owned now: the manager only requests it by action
        # and never drives it. The bridge's Spin still runs on the Nav2 safety
        # chain, so costmap awareness is kept where the turn executes.
        self.assertIn('UndockTurn', manager_text)
        self.assertNotIn('Spin.Goal()', manager_text)
        self.assertIn(
            'Spin.Goal()', UNDOCK_TURN_FILE.read_text(encoding='utf-8'))

    def test_sbc_service_logging_is_compatible_with_systemd_229(self):
        unit_text = SERVER_UNIT_FILE.read_text(encoding='utf-8')
        dropin_text = SERVER_LOG_DROPIN_FILE.read_text(encoding='utf-8')
        self.assertIn(
            'ExecStart=/home/ros/patrolbot_hw_server/start-server.sh', unit_text)
        start_text = (SERVER_UNIT_FILE.parent / 'start-server.sh').read_text(
            encoding='utf-8')
        self.assertIn(
            'exec /home/ros/patrolbot_hw_server/patrolbot_server '
            '-rh 127.0.0.1 -rrtp 7000', start_text)
        self.assertIn('Restart=always', unit_text)
        self.assertIn('StandardOutput=journal', dropin_text)
        self.assertIn('StandardError=journal', dropin_text)
        self.assertNotIn('append:', dropin_text)

        journal_text = SERVER_JOURNALD_FILE.read_text(encoding='utf-8')
        self.assertIn('Storage=persistent', journal_text)
        self.assertIn('SystemMaxUse=128M', journal_text)
        self.assertIn('SystemKeepFree=2G', journal_text)
        self.assertIn('MaxRetentionSec=30day', journal_text)

    def test_sbc_root_maintenance_assets_fail_closed(self):
        chrony = (
            SERVER_MAINTENANCE_ROOT / 'chrony-makestep.directive'
        ).read_text(encoding='utf-8')
        sshd = (
            SERVER_MAINTENANCE_ROOT / 'sshd-hardening.txt'
        ).read_text(encoding='utf-8')
        guide = (
            SERVER_MAINTENANCE_ROOT / 'README.md'
        ).read_text(encoding='utf-8')

        self.assertEqual(chrony.count('makestep 1.0 -1'), 1)
        self.assertIn('PasswordAuthentication no', sshd)
        self.assertIn('ChallengeResponseAuthentication no', sshd)
        self.assertIn('PermitRootLogin no', sshd)
        self.assertIn('robot is stationary and motors are disabled', guide)
        self.assertIn('do not install it as a drop-in', guide)
        self.assertIn('does not close PB-AUDIT-022', guide)
        self.assertIn('not included as an executable change', guide)
        self.assertIn('Wait for the LCD to report `PC Power OFF`', guide)
        self.assertIn('An SSH disconnect by itself is not proof', guide)
        self.assertNotIn('chronyd -p', guide)

    def test_scan_and_sonar_are_fail_closed_collision_sources(self):
        collision = self.params['collision_monitor']['ros__parameters']
        self.assertEqual(collision['observation_sources'], ['scan', 'sonar'])
        self.assertEqual(collision['source_timeout'], 0.5)
        for source in ('scan', 'sonar'):
            with self.subTest(source=source):
                self.assertIs(collision[source]['enabled'], True)
                self.assertEqual(collision[source]['source_timeout'], 0.5)
        self.assertEqual(collision['scan']['type'], 'scan')
        self.assertEqual(collision['scan']['topic'], '/scan')
        self.assertEqual(collision['sonar']['type'], 'pointcloud')
        self.assertEqual(collision['sonar']['topic'], '/sonar')
        self.assertEqual(collision['front_velocity_stop']['sources_names'], ['scan'])
        self.assertEqual(collision['front_velocity_stop']['min_points'], 8)
        self.assertEqual(collision['rear_velocity_stop']['sources_names'], ['sonar'])
        self.assertEqual(collision['rear_velocity_stop']['min_points'], 1)

    def test_dock_plugin_uses_typed_charge_state_not_battery_current(self):
        docking = self.params['docking_server']['ros__parameters']
        plugin = docking['charging_dock']
        self.assertEqual(
            plugin['plugin'],
            'patrolbot_docking_plugins::PatrolBotChargingDock')
        plugin_text = DOCK_PLUGIN_FILE.read_text(encoding='utf-8')
        self.assertIn('state_.charge_state', plugin_text)
        self.assertIn('"/battery"', plugin_text)
        self.assertNotIn('message->current', plugin_text)
        self.assertIn('"/patrolbot/charge_release"', plugin_text)

    def test_velocity_polygons_cover_the_full_command_envelope_with_shipped_geometry(self):
        """Check exact intervals (no sampling gaps) and geometry, not braking."""
        smoother = self.params['velocity_smoother']['ros__parameters']
        min_x, _, min_yaw = smoother['min_velocity']
        max_x, _, max_yaw = smoother['max_velocity']
        # Jazzy takes the first inclusive match: the stop/rotation zone wins
        # at ±0.01 m/s even when there is a simultaneous yaw command.
        bands = {'rotation_or_stopped': (-0.01, 0.01),
                 'forward': (0.01, max_x), 'reverse': (min_x, -0.01)}
        collision = self.params['collision_monitor']['ros__parameters']
        self.assertEqual(collision['base_frame_id'], 'base_link')
        rotation_x, reverse_x = (-0.30, 0.30), (-0.55, -0.20)
        forward_x = {
            'front_velocity_stop': rotation_x,
            'rear_velocity_stop': (0.20, 0.55),
        }
        self.assertEqual(collision['polygons'], list(forward_x))
        for name, forward in forward_x.items():
            polygon = collision[name]
            shapes = {'rotation_or_stopped': rotation_x, 'forward': forward, 'reverse': reverse_x}
            self.assertEqual(polygon['type'], 'velocity_polygon')
            self.assertEqual(polygon['action_type'], 'stop')
            self.assertIs(polygon.get('enabled', True), True)
            self.assertIs(polygon['holonomic'], False)
            self.assertEqual(polygon['velocity_polygons'], list(bands))
            for band, interval in bands.items():
                with self.subTest(polygon=name, band=band):
                    config = polygon[band]
                    self.assertEqual((config['linear_min'], config['linear_max']), interval)
                    self.assertEqual((config['theta_min'], config['theta_max']), (min_yaw, max_yaw))
                    lo, hi = shapes[band]
                    self.assertEqual(json.loads(config['points']),
                                     [[hi, 0.30], [hi, -0.30], [lo, -0.30], [lo, 0.30]])

    def test_rear_sonar_geometry_mirrors_the_sbc_profile(self):
        """PB-AUDIT-004. The Pi validates published sonar points against the
        transducers the SBC gates undocking on. Two copies of one measurement
        drifting apart would make the validation meaningless, so they are
        pinned to each other here."""
        geometry = yaml.safe_load(
            (PACKAGE_ROOT / 'config' /
             'rear_sonar_geometry.yaml').read_text(encoding='utf-8')
        )['rear_sonar_geometry']
        profile = UNDOCK_PROFILE_FILE.read_text(encoding='utf-8')
        indices = re.search(
            r'^rear_sonar_indices\s*=\s*(.+)$', profile, re.MULTILINE).group(1)
        self.assertEqual(
            [unit['index'] for unit in geometry['units']],
            [int(value) for value in indices.split(',')])
        self.assertEqual(geometry['frame_id'], 'base_link')
        # The SBC drops readings at or beyond this range before emitting them.
        self.assertEqual(geometry['max_range_m'], 4.335)
        sonar_telemetry = SERVER_FILE.with_name('sonar_telemetry.hpp')
        self.assertIn('range >= 4335.0', sonar_telemetry.read_text(encoding='utf-8'))
        # base_link is what the bridge stamps the cloud with.
        self.assertIn(
            "msg.header.frame_id = 'base_link'",
            BRIDGE_FILE.read_text(encoding='utf-8'))

    def test_reverse_safety_verifier_cannot_command_anything(self):
        """It runs against a live, motor-enabled robot; it must be incapable of
        motion by construction, not by intent."""
        verifier = (
            PACKAGE_ROOT / 'scripts' /
            'verify_reverse_safety.py').read_text(encoding='utf-8')
        rules = (
            PACKAGE_ROOT / 'scripts' /
            'reverse_safety_rules.py').read_text(encoding='utf-8')
        for forbidden in (
                'create_publisher(', 'ActionClient(', 'set_parameters',
                'send_goal', 'create_client('):
            self.assertNotIn(forbidden, verifier)
        # The rules module stays ROS-free so it can be tested offline.
        self.assertNotIn('import rclpy', rules)
        # One name per request. A batch containing any name the node cannot
        # serve comes back with an empty value list, which silently reports
        # every other parameter in that batch as missing -- indistinguishable
        # from the misconfiguration this tool exists to detect.
        self.assertIn('get_parameters([name])', verifier)
        self.assertIn('OPTIONAL_COLLISION_MONITOR_PARAMETERS', verifier)

    def test_recovery_trees_back_up_before_spin(self):
        tree_dir = PACKAGE_ROOT / 'config' / 'behavior_trees'
        for path in tree_dir.glob('*.xml'):
            root = ET.parse(path).getroot()
            round_robin = root.find('.//RoundRobin')
            self.assertIsNotNone(round_robin)
            actions = [child.tag for child in round_robin]
            self.assertLess(actions.index('BackUp'), actions.index('Spin'))
            backup = round_robin.find('BackUp')
            self.assertEqual(backup.attrib['backup_dist'], '0.10')
            self.assertEqual(backup.attrib['backup_speed'], '0.05')


if __name__ == '__main__':
    unittest.main()
