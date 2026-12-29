"""Yumi in Gazebo with the real exploration stack.

Gazebo (Yumi model, 2 LiDARs with noise) -> scan_noise -> laser_filters (real
270-degree YAMLs) -> merger -> /merged -> slam_toolbox (real params) + Nav2
(session config built by bounded_exploration_real.nav_config, same as the
robot) -> velocity_arbiter -> /cmd_vel -> Gazebo DiffDrive.

The frontier explorer and mission are the real bounded_exploration_real
nodes; only use_sim_time differs. Nothing starts moving until
  ros2 service call /bounded_exploration/start std_srvs/srv/Trigger '{}'
"""

import os
import re
import tempfile

import yaml
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node

from bounded_exploration_real.nav_config import (
    MAPPING_MAX_ANGULAR_SPEED, MAPPING_MAX_LINEAR_SPEED, circumradius, load_footprint, write_session_config)


def _truthy(context, name):
    return LaunchConfiguration(name).perform(context).lower() in ('1', 'true', 'yes')


def _value(context, name):
    return LaunchConfiguration(name).perform(context)


def build_sim_urdf(source, stddev):
    """Point the Gazebo LiDARs at /sim/* and add Gaussian range noise."""
    urdf = Path(source).read_text(encoding='utf-8')
    for side in ('front', 'rear'):
        urdf = urdf.replace(f'<topic>/{side}_lidar/scan</topic>',
                            f'<topic>/sim/{side}_lidar/scan</topic>')
    if stddev > 0.0:
        noise = ('<noise><type>gaussian</type><mean>0.0</mean>'
                 f'<stddev>{stddev:.4f}</stddev></noise>\n      </lidar>')
        urdf = re.sub(r'</lidar>', noise, urdf)
    return urdf


def launch_sim(context):
    sim_share = Path(get_package_share_directory('yumi_exploration_sim'))
    model_share = Path(get_package_share_directory('yumi_phat_bang'))
    robot_share = Path(get_package_share_directory('yumi_robot_pkg'))
    explore_share = Path(get_package_share_directory('bounded_exploration_real'))
    slam_share = Path(get_package_share_directory('slam_toolbox'))
    gz_share = Path(get_package_share_directory('ros_gz_sim'))
    sim = {'use_sim_time': True}

    noise_on = _truthy(context, 'lidar_noise')
    stddev = float(_value(context, 'lidar_noise_stddev')) if noise_on else 0.0
    urdf = build_sim_urdf(model_share / 'urdf' / 'yumi_phat_bang.sim.urdf', stddev)
    with tempfile.NamedTemporaryFile('w', prefix='yumi_exploration_sim_', suffix='.urdf',
                                     dir='/tmp', delete=False, encoding='utf-8') as f:
        f.write(urdf)
        urdf_file = f.name

    footprint = load_footprint(robot_share / 'config' / 'yumi_geometry.yaml')
    # Sim model: drive wheels stick out to y = +-0.34 m (URDF), wider than the
    # 0.60 m body in yumi_geometry.yaml; widen the footprint for the sim only.
    width = float(_value(context, 'footprint_width_m'))
    if width > 0.0:
        half_x = max(abs(x) for x, _ in footprint)
        footprint = [[half_x, width / 2], [half_x, -width / 2],
                     [-half_x, -width / 2], [-half_x, width / 2]]
    max_w = float(_value(context, 'max_angular_speed'))
    nav2_source = _value(context, 'nav2_params_file') or str(
        robot_share / 'config' / 'nav2_gostraight.yaml')
    session_config = write_session_config(
        nav2_source, footprint, allow_unknown=_truthy(context, 'allow_unknown'),
        max_angular_speed=max_w, use_sim_time=True,
        obstacle_tuning=_truthy(context, 'costmap_tuning'),
        static_map_topic='/map_nav' if _truthy(context, 'map_nav') else None,
        allow_reversing=_truthy(context, 'rpp_allow_reversing'),
        recovery_bt_xml=str(Path(get_package_share_directory('bounded_exploration_real')) /
                            'behavior_trees' / 'navigate_to_pose_backup_first.xml')
        if _truthy(context, 'recovery_backup_first') else None)

    world = _value(context, 'world')
    headless = _truthy(context, 'headless')
    # Hybrid Intel/NVIDIA laptops render on the iGPU (or llvmpipe for headless
    # EGL) by default; the two gpu_lidars then drop Gazebo to RTF ~0.35.
    nvidia = _value(context, 'use_nvidia').lower()
    nvidia_egl = '/usr/share/glvnd/egl_vendor.d/10_nvidia.json'
    if nvidia == 'true' or (nvidia == 'auto' and Path(nvidia_egl).is_file()):
        gpu_env = [SetEnvironmentVariable('__NV_PRIME_RENDER_OFFLOAD', '1'),
                   SetEnvironmentVariable('__GLX_VENDOR_LIBRARY_NAME', 'nvidia'),
                   SetEnvironmentVariable('__EGL_VENDOR_LIBRARY_FILENAMES', nvidia_egl)]
    else:
        gpu_env = []
    gz_args = f"-r {'-s --headless-rendering ' if headless else ''}{world}"
    actions = gpu_env + [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gz_share / 'launch' / 'gz_sim.launch.py')),
            launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items()),
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-world', _value(context, 'world_name'), '-file', urdf_file,
                        '-name', 'yumi', '-x', _value(context, 'x'), '-y', _value(context, 'y'),
                        '-z', '0.165', '-Y', _value(context, 'yaw')]),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': urdf, **sim}], output='screen'),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             parameters=[{'config_file': str(sim_share / 'config' / 'sim_bridge.yaml'), **sim}]),
        Node(package='topic_tools', executable='throttle', name='clock_throttle',
             arguments=['messages', '/sim/clock_raw', _value(context, 'clock_rate_hz'), '/clock'],
             parameters=[{'use_sim_time': False}], output='screen'),
    ]

    # LiDAR pipeline, same topics as yumi_robot_pkg/lidar_processing.launch.py.
    for side in ('front', 'rear'):
        actions.append(Node(
            package='yumi_exploration_sim', executable='scan_noise',
            name=f'{side}_scan_noise', output='screen',
            parameters=[{**sim, 'input_topic': f'/sim/{side}_lidar/scan',
                         'output_topic': f'/{side}_lidar/scan', 'enabled': noise_on,
                         'speckle_probability': float(_value(context, 'speckle_probability')),
                         'veil_probability': float(_value(context, 'veil_probability')),
                         'dropout_probability': float(_value(context, 'dropout_probability'))}]))
        actions.append(Node(
            package='laser_filters', executable='scan_to_scan_filter_chain',
            name=f'scan_{side}_filter', output='screen',
            # Sim-only chain (min range + wider self box); robot file unchanged.
            parameters=[_value(context, f'lidar_filter_{side}') or
                        str(sim_share / 'config' / f'sim_{side}_lidar_filter.yaml'), sim],
            remappings=[('scan', f'/{side}_lidar/scan'),
                        ('scan_filtered', f'/scan_{side}_lidar_filter')]))
    merger_params = {
        **sim, 'laser_1_topic': '/scan_front_lidar_filter',
        'laser_2_topic': '/scan_rear_lidar_filter', 'merged_scan_topic': '/merged',
        'target_frame': 'base_link', 'angle_min': -3.1415926535, 'angle_max': 3.1415926535,
        'angle_increment': 0.003482897, 'range_min': 0.15, 'range_max': 16.0}
    if _value(context, 'merger') == 'dual_laser_merger':
        actions.append(Node(package='dual_laser_merger', executable='dual_laser_merger_node',
                            name='dual_laser_merger', output='screen', parameters=[{
                                **merger_params, 'min_height': -1.0, 'max_height': 1.0,
                                'use_inf': True}]))
    else:
        actions.append(Node(package='yumi_exploration_sim', executable='scan_merger',
                            name='dual_laser_merger', output='screen',
                            # The robot's filter chain now removes body returns
                            # (LaserScanBoxFilter); keep the merger's copy off.
                            parameters=[{**merger_params, **({} if _truthy(
                                context, 'merger_self_filter') else {
                                    'self_filter_half_x': 0.0, 'self_filter_half_y': 0.0})}]))

    # SLAM with the robot's own parameters (scan_topic /merged), except
    # occupancy_threshold: sim-only copy so the robot's file stays unchanged.
    # 0.1 = a cell stays occupied while >= 10 % of the beams through it hit;
    # objects that were removed (or people) then need ~9x as many clear scans.
    slam_params = yaml.safe_load(
        (robot_share / 'config' / 'mapper_params_online_async.yaml').read_text())
    slam_params['slam_toolbox']['ros__parameters']['occupancy_threshold'] = float(
        _value(context, 'slam_occupancy_threshold'))
    with tempfile.NamedTemporaryFile('w', prefix='yumi_exploration_sim_slam_', suffix='.yaml',
                                     dir='/tmp', delete=False, encoding='utf-8') as f:
        yaml.safe_dump(slam_params, f, sort_keys=False)
        slam_params_file = f.name
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(slam_share / 'launch' / 'online_async_launch.py')),
        launch_arguments={
            'use_sim_time': 'true', 'autostart': 'true', 'use_lifecycle_manager': 'false',
            'slam_params_file': slam_params_file,
        }.items()))

    actions.append(Node(package='yumi_robot_pkg', executable='velocity_arbiter',
                        name='velocity_arbiter', output='screen',
                        parameters=[str(robot_share / 'config' / 'twist_mux.yaml'), sim]))

    # Nav2: identical node set and remappings as bounded_exploration_real/real.launch.py.
    nav_specs = [
        ('nav2_controller', 'controller_server',
         [('cmd_vel', '/cmd_vel_nav'), ('/cmd_vel', '/cmd_vel_nav')]),
        ('nav2_planner', 'planner_server', []),
        ('nav2_behaviors', 'behavior_server',
         [('cmd_vel', '/cmd_vel_nav'), ('/cmd_vel', '/cmd_vel_nav')]),
        ('nav2_velocity_smoother', 'velocity_smoother',
         [('cmd_vel', '/cmd_vel_nav'), ('/cmd_vel', '/cmd_vel_nav')]),
        ('nav2_collision_monitor', 'collision_monitor', []),
        ('nav2_bt_navigator', 'bt_navigator', []),
    ]
    for package, executable, remaps in nav_specs:
        actions.append(Node(package=package, executable=executable, name=executable,
                            parameters=[session_config], remappings=remaps, output='screen'))
    actions.append(Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_bounded_exploration_sim', output='screen',
        parameters=[{**sim, 'autostart': True, 'bond_timeout': 4.0,
                     'node_names': [name for _, name, _ in nav_specs]}]))

    actions.append(Node(
        package='frontier_exploration_ros2', executable='frontier_explorer',
        name='frontier_explorer', output='screen',
        parameters=[str(explore_share / 'config' / 'explorer.yaml'), {
            **sim, 'max_linear_speed_vmax': MAPPING_MAX_LINEAR_SPEED,
            'max_angular_speed_wmax': max_w,
            'frontier_min_clearance_m': float(_value(context, 'frontier_min_clearance_m'))}]))
    actions.append(Node(
        package='bounded_exploration_real', executable='mission',
        name='bounded_exploration_mission', output='screen', parameters=[{
            **sim, 'auto_save': _truthy(context, 'auto_save'), 'use_camera': False,
            'footprint_circumradius_m': circumradius(footprint),
            'footprint_margin_m': float(_value(context, 'footprint_margin_m')),
            'half_length_m': float(_value(context, 'half_length_m')),
            'half_width_m': float(_value(context, 'half_width_m')),
            'observation_points_enabled': _truthy(context, 'observation_points_enabled'),
            'observation_spacing_m': float(_value(context, 'observation_spacing_m')),
            'observation_max_points': int(_value(context, 'observation_max_points')),
            'mission_timeout_seconds': float(_value(context, 'mission_timeout_seconds')),
            'stuck_spin_enabled': _truthy(context, 'stuck_spin'),
            'escape_enabled': _truthy(context, 'escape'),
            # Test runs: unstick as often as needed and keep exploring; every
            # stuck event goes to <map_output_dir>/exploration_<id>_status.json.
            'stuck_spin_max_count': 0,
            'stuck_only_with_goal': True,
            'escape_stop_on_fail': False,
            'footprint_half_length_m': max(abs(x) for x, _ in footprint),
            'footprint_half_width_m': max(abs(y) for _, y in footprint),
            # Gazebo on a loaded laptop can stall ~2 s; hold instead of failing.
            'scan_stale_grace_seconds': 5.0,
            'stuck_spin_after_seconds': float(_value(context, 'stuck_spin_after_seconds')),
            'nav_map_topic': '/map_nav' if _truthy(context, 'map_nav') else '/map',
            'map_cleanup_enabled': _truthy(context, 'map_cleanup'),
            'map_output_dir': _value(context, 'map_output_dir')}]))
    if _truthy(context, 'map_nav'):
        actions.append(Node(package='bounded_exploration_real', executable='map_nav',
                            name='map_nav', output='screen', parameters=[sim]))
    if _truthy(context, 'person'):
        waypoints = [float(v) for v in _value(context, 'person_waypoints').split(',')]
        actions.append(Node(package='yumi_exploration_sim', executable='person_patrol',
                            name='person_patrol', output='screen', parameters=[{
                                'world': _value(context, 'world_name'),
                                'waypoints': waypoints,
                                'speed': float(_value(context, 'person_speed'))}]))
    actions.append(Node(package='bounded_exploration_real', executable='goal_visualizer',
                        name='bounded_exploration_goal_visualizer', output='screen',
                        parameters=[sim]))
    if _truthy(context, 'rviz'):
        actions.append(Node(package='rviz2', executable='rviz2', name='rviz_exploration',
                            arguments=['-d', str(explore_share / 'rviz' / 'exploration.rviz')],
                            parameters=[sim], output='screen'))
    return actions


def generate_launch_description():
    sim_share = Path(get_package_share_directory('yumi_exploration_sim'))
    model_share = Path(get_package_share_directory('yumi_phat_bang'))
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=str(sim_share / 'worlds' /
                                                         'yumi_exploration_large.sdf')),
        DeclareLaunchArgument('world_name', default_value='yumi_exploration_large',
                              description='<world name=...> inside the SDF'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('clock_rate_hz', default_value='100.0',
                              description='ROS /clock rate (Gazebo steps at 250 Hz)'),
        DeclareLaunchArgument('use_nvidia', default_value='auto',
                              description='auto | true | false: render Gazebo on the NVIDIA GPU'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('sim_domain_id', default_value='79'),
        DeclareLaunchArgument('gz_partition', default_value='yumi_exploration_sim'),
        DeclareLaunchArgument('lidar_noise', default_value='true',
                              description='Gaussian + speckle/veil/dropout LiDAR noise'),
        DeclareLaunchArgument('lidar_noise_stddev', default_value='0.02'),
        DeclareLaunchArgument('speckle_probability', default_value='0.0005'),
        DeclareLaunchArgument('veil_probability', default_value='0.3'),
        DeclareLaunchArgument('dropout_probability', default_value='0.01'),
        DeclareLaunchArgument('merger', default_value='python',
                              description='python | dual_laser_merger'),
        DeclareLaunchArgument('nav2_params_file', default_value=''),
        # A/B testing of the phantom-obstacle fixes; defaults = robot config.
        DeclareLaunchArgument('lidar_filter_front', default_value='',
                              description='laser_filters YAML; default config/sim_front_lidar_filter.yaml'),
        DeclareLaunchArgument('lidar_filter_rear', default_value=''),
        DeclareLaunchArgument('costmap_tuning', default_value='true',
                              description='false = Yumi obstacle-layer ranges unchanged'),
        DeclareLaunchArgument('merger_self_filter', default_value='false',
                              description='drop body points in the merger as well'),
        DeclareLaunchArgument('allow_unknown', default_value='true'),
        DeclareLaunchArgument('max_angular_speed',
                              default_value=str(MAPPING_MAX_ANGULAR_SPEED)),
        DeclareLaunchArgument('footprint_margin_m', default_value='0.80'),
        DeclareLaunchArgument('half_length_m', default_value='14.0'),
        DeclareLaunchArgument('half_width_m', default_value='14.0'),
        DeclareLaunchArgument('observation_points_enabled', default_value='true'),
        DeclareLaunchArgument('observation_spacing_m', default_value='2.0'),
        DeclareLaunchArgument('observation_max_points', default_value='6'),
        DeclareLaunchArgument('mission_timeout_seconds', default_value='3600.0'),
        DeclareLaunchArgument('auto_save', default_value='true'),
        DeclareLaunchArgument('slam_occupancy_threshold', default_value='0.25',
                              description='sim-only; robot file uses 0.1'),
        DeclareLaunchArgument('stuck_spin', default_value='true',
                              description='mission spins 360 deg when the robot stands still'),
        DeclareLaunchArgument('stuck_spin_after_seconds', default_value='15.0'),
        DeclareLaunchArgument('recovery_backup_first', default_value='true',
                              description='Nav2 recoveries: BackUp twice before Spin (own BT)'),
        DeclareLaunchArgument('rpp_allow_reversing', default_value='true',
                              description='RPP may drive backward along the path (no pivot-in-place)'),
        DeclareLaunchArgument('escape', default_value='true',
                              description='own LiDAR-checked escape when Nav2 spin/backup abort'),
        DeclareLaunchArgument('footprint_width_m', default_value='0.70',
                              description='sim footprint width (wheels at +-0.34 m); 0 = yumi_geometry.yaml'),
        DeclareLaunchArgument('frontier_min_clearance_m', default_value='0.6',
                              description='move/drop frontier goals closer than this to obstacles; 0 = off'),
        DeclareLaunchArgument('map_nav', default_value='false',
                              description='costmap/mission use /map_nav (seen-through obstacles removed)'),
        DeclareLaunchArgument('map_cleanup', default_value='false',
                              description='also save <map>_clean without floating blobs'),
        DeclareLaunchArgument('person', default_value='false',
                              description='a person-sized cylinder walks between person_waypoints'),
        DeclareLaunchArgument('person_waypoints', default_value='3.5,-6.0,3.5,-18.0',
                              description='world-frame x1,y1,x2,y2,...; default = x5 left corridor'),
        DeclareLaunchArgument('person_speed', default_value='0.7'),
        # Default: <source of this package>/maps (the launch file is symlinked
        # from install/, so resolve() points at src/). Not installed by colcon.
        DeclareLaunchArgument('map_output_dir',
                              default_value=str(Path(__file__).resolve().parents[1] / 'maps')),
        SetEnvironmentVariable('ROS_DOMAIN_ID', LaunchConfiguration('sim_domain_id')),
        SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST'),
        SetEnvironmentVariable('GZ_PARTITION', LaunchConfiguration('gz_partition')),
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', [
            str(model_share.parent), os.pathsep,
            EnvironmentVariable('GZ_SIM_RESOURCE_PATH', default_value='')]),
        OpaqueFunction(function=launch_sim),
    ])
