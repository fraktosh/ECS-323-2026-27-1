
"""Build per-robot Nav2 parameters from the installed Nav2 defaults."""

import os
import yaml
from ament_index_python.packages import get_package_share_directory


class NoAliasDumper(yaml.SafeDumper):
    def ignore_aliases(self, data):
        return True


def _walk_sim_time(d):
    if isinstance(d, dict):
        if 'ros__parameters' in d:
            d['ros__parameters']['use_sim_time'] = True
        for v in d.values():
            _walk_sim_time(v)


def build_nav2_params(ns, map_topic, out_path):
    src = os.path.join(
        get_package_share_directory('nav2_bringup'),
        'params',
        'nav2_params.yaml'
    )

    with open(src) as f:
        p = yaml.safe_load(f)

    def node(*path):
        d = p
        for k in path:
            d = d.setdefault(k, {})
        return d.setdefault('ros__parameters', {})

    scan_cfg = {
        'topic': f'/{ns}/scan',
        'max_obstacle_height': 2.0,
        'clearing': True,
        'marking': True,
        'data_type': 'LaserScan',
        'raytrace_max_range': 3.5,
        'raytrace_min_range': 0.0,
        'obstacle_max_range': 3.0,
        'obstacle_min_range': 0.0
    }

    obstacle = {
        'plugin': 'nav2_costmap_2d::ObstacleLayer',
        'enabled': True,
        'observation_sources': 'scan',
        'scan': scan_cfg
    }

    inflation = {
        'plugin': 'nav2_costmap_2d::InflationLayer',
        'cost_scaling_factor': 3.0,
        'inflation_radius': 0.35
    }

    node('bt_navigator').update(
        global_frame='map',
        robot_base_frame='base_link',
        odom_topic=f'/{ns}/odom',
        default_server_timeout=1000
    )

    cs = node('controller_server')
    cs['odom_topic'] = f'/{ns}/odom'
    cs['progress_checker_plugin'] = 'progress_checker'
    cs['progress_checker'].update(
        required_movement_radius=0.1,
        movement_time_allowance=20.0
    )

    fp = cs.setdefault('FollowPath', {})
    plug = str(fp.get('plugin', ''))

    if 'MPPI' in plug:
        fp.update(vx_max=0.22, vx_min=-0.1, wz_max=1.5)
    elif 'DWB' in plug:
        fp.update(max_vel_x=0.22, max_speed_xy=0.22, max_vel_theta=1.5)
    elif 'RegulatedPurePursuit' in plug:
        fp.update(desired_linear_vel=0.2)

    lc = node('local_costmap', 'local_costmap')
    lc.update(
        global_frame='odom',
        robot_base_frame='base_link',
        robot_radius=0.12,
        plugins=['obstacle_layer', 'inflation_layer'],
        obstacle_layer=obstacle,
        inflation_layer=inflation
    )
    lc.pop('footprint', None)

    gc = node('global_costmap', 'global_costmap')
    gc.update(
        global_frame='map',
        robot_base_frame='base_link',
        robot_radius=0.12,
        track_unknown_space=True,
        plugins=['static_layer', 'obstacle_layer', 'inflation_layer'],
        obstacle_layer=obstacle,
        inflation_layer=inflation,
        static_layer={
            'plugin': 'nav2_costmap_2d::StaticLayer',
            'map_subscribe_transient_local': True,
            'map_topic': map_topic,
            'subscribe_to_updates': False
        }
    )
    gc.pop('footprint', None)

    pl = node('planner_server')
    gb = pl.setdefault('GridBased', {})
    gb.setdefault('plugin', 'nav2_navfn_planner::NavfnPlanner')
    gb.update(allow_unknown=True, tolerance=0.5, use_astar=True)
    pl['planner_plugins'] = ['GridBased']

    node('behavior_server').update(
        global_frame='odom',
        robot_base_frame='base_link'
    )

    vs = node('velocity_smoother')
    vs.update(
        max_velocity=[0.22, 0.0, 1.5],
        min_velocity=[-0.22, 0.0, -1.5],
        odom_topic=f'/{ns}/odom',
        default_server_timeout=1000
    )

    if 'collision_monitor' in p:
        cm = node('collision_monitor')
        cm.update(base_frame_id='base_footprint', odom_frame_id='odom')
        if isinstance(cm.get('scan'), dict):
            cm['scan']['topic'] = f'/{ns}/scan'

    _walk_sim_time(p)

    os.makedirs(os.path.dirname(out_path), exist_ok=True)

    with open(out_path, 'w') as f:
        yaml.dump(p, f, Dumper=NoAliasDumper)

    return out_path
