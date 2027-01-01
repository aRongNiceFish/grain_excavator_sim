"""Build a fresh world at launch, including after YAML-only edits."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
import yaml

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, OpaqueFunction,
                            RegisterEventHandler, SetEnvironmentVariable, Shutdown)
from launch.conditions import IfCondition
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.substitutions import LaunchConfiguration

PACKAGE = 'grain_excavator_sim'


def start(context):
    share = Path(get_package_share_directory(PACKAGE))
    drive = LaunchConfiguration('drive').perform(context)
    manual = IfCondition(LaunchConfiguration('manual')).evaluate(context)
    keyboard = IfCondition(LaunchConfiguration('keyboard')).evaluate(context)
    camera = IfCondition(LaunchConfiguration('camera')).evaluate(context)
    rviz = IfCondition(LaunchConfiguration('rviz')).evaluate(context)
    autonomy = IfCondition(LaunchConfiguration('autonomy')).evaluate(context)
    lidar_test = IfCondition(LaunchConfiguration('lidar_test')).evaluate(context)
    tall_pile = IfCondition(LaunchConfiguration('tall_pile')).evaluate(context)
    lidar_profile = LaunchConfiguration('lidar_profile').perform(context)
    if not autonomy and (lidar_test or lidar_profile != 'standard'):
        raise ValueError('雷达测试和采样设置需要启用 autonomy:=true')
    dig_cycles = LaunchConfiguration('dig_cycles').perform(context)
    if autonomy and dig_cycles and not 1 <= int(dig_cycles) <= 100:
        raise ValueError('dig_cycles 需为 1～100 的整数')
    relief = float(LaunchConfiguration('dtt_relief').perform(context))
    if autonomy and (manual or drive != 'dtt_hydraulic'):
        raise ValueError('autonomy:=true 需要自动模式和 drive:=dtt_hydraulic')
    if rviz and not camera and not autonomy:
        raise ValueError('rviz:=true 需要启用相机或自主模式')
    cfg = Path(LaunchConfiguration('config').perform(context)).expanduser().resolve()
    with tempfile.NamedTemporaryFile(prefix='grain_', suffix='.world', delete=False) as f:
        world = Path(f.name)
    urdf = world.with_suffix('.urdf')
    try:
        subprocess.run([sys.executable, str(share/'scripts/world.py'), str(cfg), str(world),
                        '--dtt-relief', LaunchConfiguration('dtt_relief').perform(context),
                        '--drive', drive, '--config-dir', str(share/'config'), '--urdf', str(urdf),
                        *(['--tall-pile'] if tall_pile else []),
                        *(['--autonomy'] if autonomy else []),
                        *(['--lidar-test'] if lidar_test else []),
                        '--lidar-profile', lidar_profile,
                        *(['--manual'] if manual else []),
                        *([] if camera else ['--no-camera'])],
                       check=True)
    except Exception:
        world.unlink(missing_ok=True)
        urdf.unlink(missing_ok=True)
        raise

    def cleanup(context):
        world.unlink(missing_ok=True)
        urdf.unlink(missing_ok=True)

    paths = [str(Path(get_package_prefix(p))/'lib') for p in (PACKAGE, 'gazebo_ros')]
    if camera or autonomy:
        paths.append(str(Path(get_package_prefix('gazebo_plugins'))/'lib'))
    if os.getenv('GAZEBO_PLUGIN_PATH'):
        paths.append(os.environ['GAZEBO_PLUGIN_PATH'])
    cmd = ['gzserver', '--verbose', '-s', 'libgazebo_ros_init.so',
           '-s', 'libgazebo_ros_factory.so']
    if IfCondition(LaunchConfiguration('paused')).evaluate(context):
        cmd.append('--pause')
    processes = [
        SetEnvironmentVariable('GAZEBO_PLUGIN_PATH', os.pathsep.join(paths)),
        SetEnvironmentVariable('GAZEBO_MODEL_DATABASE_URI', ''),
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
        ExecuteProcess(cmd=cmd+[str(world)], output='screen', on_exit=[Shutdown()]),
        ExecuteProcess(cmd=['gzclient'], condition=IfCondition(LaunchConfiguration('gui')),
                       output='screen', on_exit=[Shutdown()]),
    ]
    if drive != 'legacy':
        controller = 'manual_controller' if manual else 'upper_arm_controller'
        spawner = Node(package='controller_manager', executable='spawner',
                       arguments=['joint_state_broadcaster', controller, '--activate-as-group',
                                  '--switch-timeout', '3600', '--controller-manager-timeout', '60'],
                       output='screen')
        processes.append(Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            parameters=[{'robot_description': ParameterValue(urdf.read_text(), value_type=str),
                         'use_sim_time': True}]))

        def activated(event, context):
            if context.is_shutdown:
                return []
            if event.returncode:
                return [Shutdown(reason='Controller activation failed')]
            if manual:
                return []
            if autonomy:
                description = ParameterValue(urdf.read_text(), value_type=str)
                fusion = Node(package=PACKAGE, executable='lidar_fusion', output='screen',
                              parameters=[{'use_sim_time': True, 'robot_description': description}])
                if lidar_test:
                    return [fusion]
                scene = ET.parse(world)
                plan = scene.find(".//plugin[@name='grain_cycle']")
                overrides = {}
                for key, cast in [('transfer_goal_m3', float), ('max_replans', int),
                                  ('minimum_scan_coverage', float), ('max_depth', float), ('scoop_stop_seconds', float),
                                  ('scoop_full_fraction', float), ('scoop_relief_fraction', float)]:
                    value = LaunchConfiguration(key).perform(context)
                    if value:
                        overrides[key] = cast(value)
                scene_config = yaml.safe_load(cfg.read_text())
                ship_hold = scene_config.get('ship_hold', {})
                if 'continuum' in scene_config:
                    overrides['dump_height'] = float(scene_config['continuum'].get('dump_height', 1.9))
                    overrides['progressive_scoop'] = True
                    overrides['deep_scoop'] = IfCondition(LaunchConfiguration('deep_scoop')).evaluate(context)
                    overrides['floor_contact'] = IfCondition(LaunchConfiguration('floor_contact')).evaluate(context)
                if 'minimum_scan_coverage' in ship_hold:
                    overrides.setdefault('minimum_scan_coverage',
                                         float(ship_hold['minimum_scan_coverage']))
                return [fusion, Node(package=PACKAGE, executable='autonomous_excavation',
                             parameters=[str(share/'config/autonomy.yaml'), {
                                 'use_sim_time': True,
                                 **overrides,
                                 'cycles': int(dig_cycles or plan.findtext('cycles')),
                                 'grain_radius': float(plan.findtext('grain_radius')),
                                 'initial': list(map(float, plan.findtext('stage').split()[1:])),
                                 'dump_yaw': float(plan.findtext('yaw')),
                                 'time_scale': float(plan.findtext('time_scale')),
                                 'robot_description': description,
                                 'relief_pa': 34.3e6*relief}],
                             output='screen')]
            return [ExecuteProcess(
                cmd=[sys.executable, str(share/'scripts/trajectory.py'), str(world),
                     '--ros-args', '-p', 'use_sim_time:=true'], output='screen')]

        processes.extend([RegisterEventHandler(OnProcessExit(
            target_action=spawner, on_exit=activated)), spawner])
    if rviz:
        processes.append(ExecuteProcess(
            cmd=['rviz2', '-d', str(share/'config'/('lidar.rviz' if autonomy else 'cab_camera.rviz')),
                 '--ros-args', '-p', 'use_sim_time:=true'], output='screen'))
    if manual and keyboard:
        executable = Path(get_package_prefix(PACKAGE))/'lib'/PACKAGE/'excavator_keyboard'
        processes.append(ExecuteProcess(cmd=[str(executable)], output='screen',
                                        on_exit=[Shutdown()]))
    return processes


def generate_launch_description():
    default = Path(get_package_share_directory(PACKAGE))/'config/demo.yaml'
    return LaunchDescription([
        DeclareLaunchArgument('drive', default_value='standard', choices=['standard', 'hydraulic', 'dtt_hydraulic', 'legacy']),
        DeclareLaunchArgument('dtt_relief', default_value='1.0',
                              description='DTT supply and swing relief fraction in (0, 1]'),
        DeclareLaunchArgument('autonomy', default_value='false',
                              description='Enable LiDAR-driven C++ autonomous excavation'),
        DeclareLaunchArgument('lidar_test', default_value='false',
                              description='Hold the initial pose and scan four reference targets'),
        DeclareLaunchArgument('lidar_profile', default_value='standard', choices=['standard', 'dense'],
                              description='3D rays per sensor per scan: 122x57 or 182x85'),
        DeclareLaunchArgument('tall_pile', default_value='false', choices=['true', 'false'],
                              description='Use the alternate front pile from the continuum scene'),
        DeclareLaunchArgument('deep_scoop', default_value='true', choices=['true', 'false'],
                              description='Dig until full, powered relief or stroke end in continuum scenes'),
        DeclareLaunchArgument('floor_contact', default_value='true', choices=['true', 'false'],
                              description='On tooth touchdown, trim bucket pitch and pull along the hold floor'),
        DeclareLaunchArgument('scoop_stop_seconds', default_value='',
                              description='Continuous powered pressure duration before stopping (s)'),
        DeclareLaunchArgument('scoop_full_fraction', default_value='',
                              description='Fraction of measured cavity capacity for deep scoop'),
        DeclareLaunchArgument('scoop_relief_fraction', default_value='',
                              description='Powered chamber pressure threshold relative to DTT relief'),
        DeclareLaunchArgument('max_depth', default_value='',
                              description='Maximum penetration below the observed surface (m)'),
        DeclareLaunchArgument('dig_cycles', default_value=''),
        DeclareLaunchArgument('transfer_goal_m3', default_value='',
                              description='Target solid volume in B, bounded by dig_cycles'),
        DeclareLaunchArgument('max_replans', default_value='',
                              description='Replan budget per free-space move, 0 to stop'),
        DeclareLaunchArgument('minimum_scan_coverage', default_value='',
                              description='Minimum observed work-grid fraction required before selecting a cut'),
        DeclareLaunchArgument('config', default_value=str(default)),
        DeclareLaunchArgument('manual', default_value='false'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('camera', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('keyboard', default_value=LaunchConfiguration('gui')),
        DeclareLaunchArgument('paused', default_value='false'),
        OpaqueFunction(function=start),
    ])
