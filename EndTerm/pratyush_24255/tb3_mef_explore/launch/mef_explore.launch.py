"""Staged launch for 3x TurtleBot3 burger MEF-Explore.

  stage:=1  Gazebo world + N namespaced burgers (bridges, TF, robot_state_publisher)
  stage:=2  + slam_toolbox and Nav2 per robot
  stage:=3  + comm_manager and map_merger
  stage:=4  + explorers in 'nearest frontier' mode        (use n_robots:=1 for the single-robot test)
  stage:=5  + explorers in full MEF-Explore mode          (n_robots:=3)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, GroupAction,
                            IncludeLaunchDescription, LogInfo, OpaqueFunction, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace

from tb3_mef_explore.nav2_params import build_nav2_params
from tb3_mef_explore.sdf_tools import make_namespaced_sdf

TF_REMAP = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
TMP = '/tmp/tb3_mef'


def parse_spawn(text, n):
    pts = []
    for tok in text.split(';'):
        tok = tok.strip()
        if tok:
            x, y = tok.split(',')
            pts.append((float(x), float(y)))
    while len(pts) < n:
        pts.append((-2.0, -1.0 + len(pts)))
    return pts[:n]


def bridge_args(ns):
    return [f'/{ns}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            f'/{ns}/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            f'/{ns}/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            f'/{ns}/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
            f'/{ns}/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model']


def find_urdf(model):
    for pkg, sub in (('turtlebot3_gazebo', 'urdf'), ('turtlebot3_description', 'urdf')):
        try:
            path = os.path.join(get_package_share_directory(pkg), sub, f'turtlebot3_{model}.urdf')
        except Exception:
            continue
        if os.path.exists(path):
            return path
    raise FileNotFoundError('turtlebot3 burger URDF not found in turtlebot3_gazebo / turtlebot3_description')

def launch_setup(context):
    lc = lambda k: LaunchConfiguration(k).perform(context)  # noqa: E731
    stage, n = int(lc('stage')), int(lc('n_robots'))
    r_comm, world, d_s = float(lc('r_comm')), lc('world'), float(lc('sensor_range'))
    spawn = parse_spawn(lc('spawn'), n)
    names = [f'tb3_{i + 1}' for i in range(n)]
    spawn_flat = [float(v) for xy in spawn for v in xy]

    gz_share = get_package_share_directory('turtlebot3_gazebo')
    world_path = world if os.path.isabs(world) else os.path.join(gz_share, 'worlds', world)
    sdf_src = os.path.join(gz_share, 'models', 'turtlebot3_burger', 'model.sdf')
    with open(find_urdf('burger')) as f:
        urdf = f.read()

    acts = [
        LogInfo(msg=f'[mef] stage={stage} robots={names} spawn={spawn} world={world_path}'),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(gz_share, 'models')),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('ros_gz_sim'),
                                                       'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': f'-r -v2 {world_path}', 'on_exit_shutdown': 'true'}.items()),
        Node(
               package='ros_gz_bridge',
               executable='parameter_bridge',
               name='clock_bridge',
               output='screen',
               arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
               parameters=[{'use_sim_time': True}],
       ),

    ]
    # ---- stage 1: robots ----
    for i, ns in enumerate(names):
        sdf = make_namespaced_sdf(sdf_src, ns, f'{TMP}/{ns}.sdf')
        acts.append(Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
                         arguments=bridge_args(ns), parameters=[{'use_sim_time': True}]))
        acts.append(Node(package='robot_state_publisher', executable='robot_state_publisher',
                         namespace=ns, output='screen', remappings=TF_REMAP,
                         parameters=[{'robot_description': urdf, 'use_sim_time': True}]))
        x, y = spawn[i]
        acts.append(TimerAction(period=4.0 + 2.0 * i, actions=[
            Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-name', ns, '-file', sdf, '-x', str(x), '-y', str(y), '-z', '0.01', '-Y', '0.0'])]))

    # ---- stage 2: SLAM + Nav2 ----
    if stage >= 2:
        map_topic_kind = 'map' if stage < 3 else 'merged_map'
        nav2_launch = os.path.join(get_package_share_directory('nav2_bringup'), 'launch', 'navigation_launch.py')
        for i, ns in enumerate(names):
            slam = {
                'solver_plugin': 'solver_plugins::CeresSolver',
                'ceres_linear_solver': 'SPARSE_NORMAL_CHOLESKY',
                'ceres_preconditioner': 'SCHUR_JACOBI',
                'ceres_trust_strategy': 'LEVENBERG_MARQUARDT',
                'ceres_dogleg_type': 'TRADITIONAL_DOGLEG',
                'ceres_loss_function': 'None',
                'odom_frame': 'odom', 'map_frame': 'map', 'base_frame': 'base_footprint',
                'scan_topic': f'/{ns}/scan', 'mode': 'mapping',
                'resolution': 0.05, 'max_laser_range': 3.5, 'minimum_time_interval': 0.2,
                'transform_publish_period': 0.02, 'map_update_interval': 1.0,
                'transform_timeout': 0.2, 'tf_buffer_duration': 30.0,
                'use_scan_matching': True, 'use_scan_barycenter': True,
                'minimum_travel_distance': 0.1, 'minimum_travel_heading': 0.1,
                'do_loop_closing': True, 'use_sim_time': True,
            }
            params = build_nav2_params(ns, f'/{ns}/{map_topic_kind}', f'{TMP}/{ns}_nav2.yaml')
            acts.append(TimerAction(period=12.0 + 1.5 * i, actions=[
            Node(
                package='slam_toolbox',
                executable='async_slam_toolbox_node',
                name='slam_toolbox',
                namespace=ns,
                output='screen',
                parameters=[slam],
                remappings=TF_REMAP + [('/map', f'/{ns}/map')]
            ),

            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_slam',
                namespace=ns,
                output='screen',
                parameters=[{
                    'use_sim_time': True,
                    'autostart': True,
                    'node_names': ['slam_toolbox'],
                }]
            ),

            GroupAction([
                PushRosNamespace(ns),
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(nav2_launch),
                    launch_arguments={
                        'namespace': ns,
                        'use_sim_time': 'true',
                        'autostart': 'true',
                        'params_file': params,
                        'use_composition': 'False',
                        'use_respawn': 'False'
                    }.items()
                )
            ]),
        ]))

    # ---- stage 3: communication + map merging ----
    if stage >= 3:
        acts.append(TimerAction(period=15.0, actions=[
            Node(package='tb3_mef_explore', executable='comm_manager', output='screen',
                 parameters=[{'robot_names': names, 'spawn_xy': spawn_flat, 'r_comm': r_comm, 'use_sim_time': True}]),
            Node(package='tb3_mef_explore', executable='map_merger', output='screen',
                 parameters=[{'robot_names': names, 'spawn_xy': spawn_flat, 'use_sim_time': True}]),
        ]))

    # ---- stage 4/5: explorers ----
    if stage >= 4:
        mode = 'nearest' if stage == 4 else 'mef'
        for i, ns in enumerate(names):
            acts.append(TimerAction(period=30.0, actions=[
                Node(package='tb3_mef_explore', executable='mef_explorer', namespace=ns, output='screen',
                     remappings=TF_REMAP,
                     parameters=[{'robot_index': i, 'n_robots': n, 'spawn_xy': spawn_flat, 'mode': mode,
                                  'sensor_range': d_s, 'use_sim_time': True}])]))
    return acts


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('stage', default_value='5'),
        DeclareLaunchArgument('n_robots', default_value='3'),
        DeclareLaunchArgument('world', default_value='turtlebot3_house.world',
                              description='file in turtlebot3_gazebo/worlds, or an absolute path'),
        DeclareLaunchArgument('spawn', default_value='-2.0,-1.0;-2.0,0.0;-2.0,1.0',
                              description='"x,y;x,y;..." world spawn points (yaw is always 0)'),
        DeclareLaunchArgument('sensor_range', default_value='3.5',
                              description='d_s in eq. 11 [m]; keep <= r_comm or rendezvous will not trigger a merge'),
        DeclareLaunchArgument('r_comm', default_value='4.0', description='high-speed range [m]; <=0 = infinite'),
        OpaqueFunction(function=launch_setup),
    ])
