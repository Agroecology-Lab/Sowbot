"""devkit.launch.py structure, with the ROS launch API replaced by recording stand-ins."""

import importlib.util
import os
import runpy
import sys
import unittest
from pathlib import Path
from types import ModuleType
from unittest.mock import patch

import yaml

LAUNCH_FILE = Path(__file__).parents[1] / 'src' / 'devkit_bringup' / 'launch' / 'devkit.launch.py'
BRIDGE_LAUNCH_FILE = LAUNCH_FILE.with_name('mavlink_bridge.launch.py')
BRIDGE_SETUP_FILE = LAUNCH_FILE.parents[2] / 'devkit_mavlink_bridge' / 'setup.py'
DRIVER_SETUP_FILE = LAUNCH_FILE.parents[2] / 'devkit_driver' / 'setup.py'
ENV_KEYS = ('MAVLINK_ENDPOINT', 'NTRIP_ENABLED', 'MAP_ORIGIN_LAT', 'MAP_ORIGIN_LON', 'MAP_YAW_DEG',
            'GPS_PORT_ROVER', 'GPS_PORT_ROVER1', 'MCU_PORT', 'TMAP2_FILE', 'FOURREEL_URL')


class Recorded:
    """Keep the constructor arguments of any launch action or substitution."""

    def __init__(self, *args, **kwargs):
        self.args, self.kwargs = args, kwargs


def _stub_modules() -> dict[str, ModuleType]:
    names = {
        'launch': ['LaunchDescription'],
        'launch.actions': ['DeclareLaunchArgument', 'ExecuteProcess', 'GroupAction', 'IncludeLaunchDescription',
                           'SetEnvironmentVariable', 'TimerAction', 'RegisterEventHandler', 'OpaqueFunction'],
        'launch.conditions': ['IfCondition', 'UnlessCondition'],
        'launch.launch_description_sources': ['PythonLaunchDescriptionSource'],
        'launch.substitutions': ['EnvironmentVariable', 'LaunchConfiguration', 'PythonExpression',
                                 'PathJoinSubstitution'],
        'launch_ros.actions': ['Node'],
        'launch_ros.parameter_descriptions': ['ParameterValue'],
    }
    modules = {}
    for module_name, classes in names.items():
        module = ModuleType(module_name)
        for class_name in classes:
            setattr(module, class_name, type(class_name, (Recorded,), {}))
        modules[module_name] = module
    modules['launch'].LaunchDescription = lambda actions=(): list(actions)
    ament = ModuleType('ament_index_python.packages')
    ament.get_package_share_directory = lambda package: f'/share/{package}'
    modules['ament_index_python'] = ModuleType('ament_index_python')
    modules['ament_index_python.packages'] = ament
    modules['launch_ros'] = ModuleType('launch_ros')
    return modules


def _walk(item):
    """Yield every recorded object reachable from item."""
    if isinstance(item, Recorded):
        yield item
        yield from _walk(list(item.args))
        yield from _walk(list(item.kwargs.values()))
    elif isinstance(item, (list, tuple)):
        for child in item:
            yield from _walk(child)
    elif isinstance(item, dict):
        yield from _walk(list(item.values()))


def _description(launch_file=LAUNCH_FILE, **env):
    """Return the launch description built with the given environment."""
    with patch.dict(os.environ, {key: '' for key in ENV_KEYS}), patch.dict(os.environ, env):
        with patch.dict(sys.modules, _stub_modules()):
            spec = importlib.util.spec_from_file_location('devkit_launch_under_test', launch_file)
            module = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(module)
            return module.generate_launch_description()


def _nodes(description, **match):
    return [item for item in _walk(description)
            if type(item).__name__ == 'Node' and all(item.kwargs.get(k) == v for k, v in match.items())]


def _includes_bridge(description):
    return any(type(item).__name__ == 'PythonLaunchDescriptionSource'
               and str(item.args[0]).endswith('mavlink_bridge.launch.py') for item in _walk(description))


def _evaluate(expression, sim):
    """Evaluate a PythonExpression with every LaunchConfiguration replaced by the sim value."""
    parts = [sim if type(part).__name__ == 'LaunchConfiguration' else str(part) for part in expression.args[0]]
    return eval(''.join(parts))  # pylint: disable=eval-used


def _driver_handle_cmd_vel(description):
    """Return the handle_cmd_vel launch argument passed to devkit_driver.launch.py."""
    (include,) = [item for item in _walk(description) if type(item).__name__ == 'IncludeLaunchDescription'
                  and str(item.args[0].args[0]).endswith('devkit_driver.launch.py')]
    return dict(include.kwargs['launch_arguments'])['handle_cmd_vel']


def _bridge_group(description):
    (group,) = [item for item in _walk(description) if type(item).__name__ == 'GroupAction'
                and any(type(i).__name__ == 'PythonLaunchDescriptionSource'
                        and str(i.args[0]).endswith('mavlink_bridge.launch.py') for i in _walk(item))]
    return group


class TestMavlinkBridgeInclude(unittest.TestCase):
    def test_bridge_launch_starts_the_installed_gnss_relay(self):
        """The bridge launch must start one relay whose executable is installed by the package."""
        description = _description(BRIDGE_LAUNCH_FILE)
        (relay,) = _nodes(description, package='devkit_mavlink_bridge', name='gnss_relay')
        self.assertNotIn('condition', relay.kwargs)
        bridge = _nodes(description, package='devkit_mavlink_bridge', executable='mavlink_bridge_node')
        self.assertEqual(len(bridge), 1)

        with patch('setuptools.setup') as setup:
            runpy.run_path(str(BRIDGE_SETUP_FILE))

        scripts = setup.call_args.kwargs['entry_points']['console_scripts']
        target = 'devkit_mavlink_bridge.gnss_relay_node:main'
        self.assertIn(f'{relay.kwargs["executable"]} = {target}', scripts)

    def test_bridge_is_included_with_an_endpoint(self):
        """Verify MAVLINK_ENDPOINT includes mavlink_bridge.launch.py."""
        for endpoint in ('/dev/ttyACM2', '" /dev/ttyACM2 "'):
            self.assertTrue(_includes_bridge(_description(MAVLINK_ENDPOINT=endpoint)))

    def test_bridge_is_not_included_without_an_endpoint(self):
        """Verify no endpoint means no bridge include."""
        self.assertFalse(_includes_bridge(_description()))

    def test_placeholder_endpoint_is_refused(self):
        """Verify the placeholder endpoint stops the launch description."""
        with self.assertRaises(RuntimeError):
            _description(MAVLINK_ENDPOINT='TODO_SERIAL_DEVICE_HERE')

    def test_bridge_group_runs_only_when_sim_is_not_true(self):
        """Verify the bridge group's condition is UnlessCondition on the sim argument."""
        condition = _bridge_group(_description(MAVLINK_ENDPOINT='/dev/ttyACM2')).kwargs['condition']
        self.assertEqual(type(condition).__name__, 'UnlessCondition')
        self.assertEqual(type(condition.args[0]).__name__, 'LaunchConfiguration')
        self.assertEqual(condition.args[0].args, ('sim',))

    def test_driver_leaves_cmd_vel_to_the_bridge(self):
        """Verify handle_cmd_vel is false for the driver when the bridge runs and true otherwise."""
        with_bridge = _driver_handle_cmd_vel(_description(MAVLINK_ENDPOINT='/dev/ttyACM2'))
        without = _driver_handle_cmd_vel(_description())
        self.assertEqual(_evaluate(with_bridge, 'false'), 'false')
        self.assertEqual(_evaluate(without, 'false'), 'true')

    def test_driver_handles_cmd_vel_in_sim_whatever_the_spelling(self):
        """Verify sim true, True, 1 and padded values all give the driver cmd_vel, as IfCondition reads them."""
        expression = _driver_handle_cmd_vel(_description(MAVLINK_ENDPOINT='/dev/ttyACM2'))
        for sim in ('true', 'True', '1', ' TRUE '):
            with self.subTest(sim=sim):
                self.assertEqual(_evaluate(expression, sim), 'true')
        for sim in ('false', 'False', '0'):
            with self.subTest(sim=sim):
                self.assertEqual(_evaluate(expression, sim), 'false')


class TestFusionCorePath(unittest.TestCase):
    def test_fusioncore_and_relay_are_present_without_an_endpoint(self):
        """Verify FusionCore and the /fusion/odom to /fc/odom relay are launched with no endpoint."""
        description = _description()
        self.assertTrue(_nodes(description, package='fusioncore_ros'))
        self.assertTrue(_nodes(description, name='fusion_odom_to_fc_relay',
                               arguments=['/fusion/odom', '/fc/odom']))

    def test_fusioncore_gate_follows_the_endpoint(self):
        """Verify the FusionCore group's condition expression carries the endpoint state."""
        def gate(description):
            groups = [item for item in _walk(description) if type(item).__name__ == 'GroupAction'
                      and _nodes(item, package='fusioncore_ros')]
            self.assertEqual(len(groups), 1)
            return [p for e in _walk(groups[0].kwargs['condition']) if type(e).__name__ == 'PythonExpression'
                    for p in e.args[0]]
        self.assertEqual(gate(_description())[-1], 'False')
        self.assertEqual(gate(_description(MAVLINK_ENDPOINT='/dev/ttyACM2'))[-1], 'True')

    def test_fusioncore_runs_in_sim_with_an_endpoint_however_sim_is_spelled(self):
        """Verify the FusionCore gate evaluates true for sim true, True and 1 even with an endpoint."""
        description = _description(MAVLINK_ENDPOINT='/dev/ttyACM2')
        (group,) = [item for item in _walk(description) if type(item).__name__ == 'GroupAction'
                    and _nodes(item, package='fusioncore_ros')]
        (expression,) = [e for e in _walk(group.kwargs['condition']) if type(e).__name__ == 'PythonExpression']
        for sim, expected in (('true', True), ('True', True), ('1', True), ('false', False), ('0', False)):
            with self.subTest(sim=sim):
                self.assertEqual(_evaluate(expression, sim), expected)


class TestMapOdom(unittest.TestCase):
    def test_identity_static_transform_without_an_origin(self):
        """Verify no origin keeps the identity map -> odom and no anchor node."""
        description = _description()
        self.assertTrue(_nodes(description, name='map_to_odom_static'))
        self.assertFalse(_nodes(description, name='map_odom_anchor'))

    def test_anchor_replaces_the_static_transform_with_an_origin(self):
        """Verify an origin launches the anchor with the surveyed values and drops the identity transform."""
        description = _description(MAP_ORIGIN_LAT='51.5', MAP_ORIGIN_LON='-2.25', MAP_YAW_DEG='12',
                                   MAVLINK_ENDPOINT='/dev/ttyACM2')
        self.assertFalse(_nodes(description, name='map_to_odom_static'))
        (anchor,) = _nodes(description, name='map_odom_anchor')
        self.assertEqual(anchor.kwargs['parameters'], [{
            'origin_lat': 51.5, 'origin_lon': -2.25, 'map_yaw_deg': 12.0,
            'fix_topic': 'fc/ekf_fix', 'odom_topic': 'fc/odom'}])

    def test_anchor_reads_the_gnss_fix_without_the_bridge(self):
        """Verify the anchor listens to /gnss/fix when the bridge is not running."""
        description = _description(MAP_ORIGIN_LAT='51.5', MAP_ORIGIN_LON='-2.25')
        (anchor,) = _nodes(description, name='map_odom_anchor')
        self.assertEqual(anchor.kwargs['parameters'][0]['fix_topic'], 'gnss/fix')

    def test_invalid_origin_is_refused(self):
        """Verify a half-set, non-numeric or out-of-range origin stops the launch description."""
        for env in ({'MAP_ORIGIN_LAT': '51.5'}, {'MAP_ORIGIN_LAT': 'x', 'MAP_ORIGIN_LON': '1'},
                    {'MAP_ORIGIN_LAT': '95', 'MAP_ORIGIN_LON': '1'},
                    {'MAP_ORIGIN_LAT': '51', 'MAP_ORIGIN_LON': '1', 'MAP_YAW_DEG': 'nan'}):
            with self.subTest(env=env), self.assertRaises(RuntimeError):
                _description(**env)


class TestNtripGate(unittest.TestCase):
    def test_ntrip_runs_for_the_bridge_without_an_sbc_receiver(self):
        """Verify NTRIP_ENABLED with a bridge endpoint starts ntrip_client although GPS_PORT_ROVER is virtual."""
        nodes = _nodes(_description(MAVLINK_ENDPOINT='/dev/ttyACM2', NTRIP_ENABLED='true',
                                    GPS_PORT_ROVER='virtual'), package='ntrip_client')
        self.assertEqual(len(nodes), 1)
        self.assertEqual(nodes[0].kwargs['parameters'], [
            '/share/devkit_bringup/config/ntrip.yaml',
            str(LAUNCH_FILE.parent.parent / 'config' / 'ntrip_secrets.yaml')])
        self.assertEqual(type(nodes[0].kwargs['condition']).__name__, 'UnlessCondition')

    def test_ntrip_stays_off_when_disabled(self):
        """Verify the bridge endpoint alone does not start ntrip_client."""
        self.assertEqual(_nodes(_description(MAVLINK_ENDPOINT='/dev/ttyACM2'), package='ntrip_client'), [])

    def test_ntrip_parameters_load_secrets_after_public_configuration(self):
        """Credentials created in the source tree override the installed public defaults."""
        (node,) = _nodes(_description(MAVLINK_ENDPOINT='/dev/ttyACM2', NTRIP_ENABLED='true'),
                         package='ntrip_client')
        self.assertEqual(node.kwargs['executable'], 'ntrip_ros.py')
        self.assertEqual(node.kwargs['name'], 'ntrip_client_node')
        self.assertEqual(node.kwargs['parameters'], [
            '/share/devkit_bringup/config/ntrip.yaml',
            str(LAUNCH_FILE.resolve().parents[1] / 'config' / 'ntrip_secrets.yaml'),
        ])

    def test_quoted_mavlink_endpoint_enables_bridge_and_ntrip(self):
        """Quoted .env values must select the same hardware path as bare endpoints."""
        description = _description(MAVLINK_ENDPOINT='  "/dev/ttyACM2"  ', NTRIP_ENABLED='true')
        self.assertTrue(_includes_bridge(description))
        self.assertEqual(len(_nodes(description, package='ntrip_client')), 1)

    def test_ntrip_stays_off_without_any_receiver_or_bridge(self):
        """Verify NTRIP_ENABLED alone, with virtual ports and no endpoint, starts nothing."""
        self.assertEqual(_nodes(_description(NTRIP_ENABLED='true', GPS_PORT_ROVER='virtual'),
                                package='ntrip_client'), [])


class TestFourReelObstacleStop(unittest.TestCase):
    def test_nothing_is_added_without_a_url(self):
        description = _description()
        self.assertFalse(_nodes(description, executable='collision_monitor'))
        self.assertEqual(self._smoother_output(description, 'false'), 'cmd_vel')

    def test_url_puts_collision_monitor_after_the_smoother_on_real_hardware(self):
        description = _description(FOURREEL_URL='http://192.168.77.1')
        (group,) = [item for item in _walk(description) if type(item).__name__ == 'GroupAction'
                    and _nodes(item, executable='collision_monitor')]
        self.assertEqual(type(group.kwargs['condition']).__name__, 'UnlessCondition')
        self.assertEqual(len(_nodes(group, executable='fourreel_bridge')), 1)
        self.assertEqual(self._smoother_output(description, 'false'), 'cmd_vel_smoothed')

    def test_bridge_and_monitor_load_the_same_timeout_configuration(self):
        description = _description(FOURREEL_URL='http://192.168.77.1')
        shared = '/share/devkit_bringup/config/collision_monitor.yaml'
        for executable in ('fourreel_bridge', 'collision_monitor'):
            (node,) = _nodes(description, executable=executable)
            self.assertIn(shared, node.kwargs['parameters'])

    def test_sim_keeps_the_smoother_on_cmd_vel(self):
        description = _description(FOURREEL_URL='http://192.168.77.1')
        for sim in ('true', '1', ' TRUE '):
            with self.subTest(sim=sim):
                self.assertEqual(self._smoother_output(description, sim), 'cmd_vel')

    def test_whitespace_url_keeps_the_unconfigured_velocity_path(self):
        """Blank environment values must not divert Nav2 commands to a missing monitor."""
        description = _description(FOURREEL_URL=' \t ')
        self.assertFalse(_nodes(description, executable='fourreel_bridge'))
        self.assertFalse(_nodes(description, executable='collision_monitor'))
        self.assertEqual(self._smoother_output(description, 'false'), 'cmd_vel')

    def test_monitor_is_managed_once_in_the_same_real_hardware_group(self):
        """The optional monitor must not be managed by the always present Nav2 lifecycle manager."""
        description = _description(FOURREEL_URL=' http://cam.example:8080 ')
        (group,) = [item for item in _walk(description) if type(item).__name__ == 'GroupAction'
                    and _nodes(item, executable='collision_monitor')]
        (bridge,) = _nodes(group, executable='fourreel_bridge')
        self.assertIn({'url': 'http://cam.example:8080'}, bridge.kwargs['parameters'])
        (manager,) = _nodes(group, executable='lifecycle_manager')
        self.assertIn({'autostart': True, 'node_names': ['collision_monitor']}, manager.kwargs['parameters'])
        (navigation_manager,) = _nodes(description, name='lifecycle_manager_navigation')
        (path,) = [p for p in navigation_manager.kwargs['parameters'] if isinstance(p, str)]
        params = self._read_config(path)[navigation_manager.kwargs['name']]['ros__parameters']
        self.assertNotIn('collision_monitor', params['node_names'])

    def test_loaded_config_connects_smoother_and_camera_to_monitor(self):
        """Check that the files selected by launch complete the velocity and depth paths."""
        description = _description(FOURREEL_URL='http://cam.example')
        (monitor,) = _nodes(description, executable='collision_monitor')
        (path,) = monitor.kwargs['parameters']
        config = self._read_config(path)
        params = config[monitor.kwargs['name']]['ros__parameters']

        self.assertEqual(params['cmd_vel_in_topic'], self._smoother_output(description, 'false'))
        self.assertEqual(params['cmd_vel_out_topic'], 'cmd_vel')
        self.assertGreater(config['/**']['ros__parameters']['source_timeout'], 0.0)
        (source,) = params['observation_sources']
        self.assertEqual((params[source]['type'], params[source]['topic']), ('pointcloud', 'obstacle_points'))
        self.assertTrue(any(params[zone]['action_type'] == 'stop' for zone in params['polygons']))

    def test_launch_loads_camera_configuration_for_the_installed_bridge(self):
        """Match the camera parameter namespace and executable to the launch action."""
        description = _description(FOURREEL_URL='http://cam.example')
        (bridge,) = _nodes(description, package='devkit_driver', executable='fourreel_bridge')
        (monitor,) = _nodes(description, executable='collision_monitor')
        (camera_path,) = [
            path for path in bridge.kwargs['parameters']
            if isinstance(path, str) and Path(path).name == 'fourreel.yaml'
        ]
        camera = self._read_config(camera_path)[bridge.kwargs['name']]['ros__parameters']
        (monitor_path,) = monitor.kwargs['parameters']
        collision = self._read_config(monitor_path)[monitor.kwargs['name']]['ros__parameters']
        self.assertEqual(camera['frame_id'], collision['base_frame_id'])
        for name in ('fx', 'fy', 'cx', 'cy'):
            with self.subTest(intrinsic=name):
                self.assertEqual(camera[name], 0.0)

        with patch('setuptools.setup') as setup:
            runpy.run_path(str(DRIVER_SETUP_FILE))
        scripts = setup.call_args.kwargs['entry_points']['console_scripts']
        executable = bridge.kwargs['executable']
        self.assertIn(f'{executable} = devkit_driver.fourreel_bridge:main', scripts)

    @staticmethod
    def _read_config(path):
        config_dir = LAUNCH_FILE.parents[1] / 'config'
        return yaml.safe_load((config_dir / Path(path).name).read_text(encoding='utf-8'))

    @staticmethod
    def _smoother_output(description, sim):
        (smoother,) = _nodes(description, executable='velocity_smoother')
        return _evaluate(dict(smoother.kwargs['remappings'])['cmd_vel_smoothed'], sim)


if __name__ == '__main__':
    unittest.main()
