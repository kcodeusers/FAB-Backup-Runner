"""Isolated smoke Nav2. No AMCL or recovery motion outside the reserved lane."""
from pathlib import Path
import os
import json
import yaml
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    root = Path(__file__).resolve().parent
    out = Path(os.environ['AMR_RUN_DIR'])
    cfg = json.loads((root/'config/smoke.json').read_text())
    p = yaml.safe_load(Path('/opt/ros/jazzy/share/nav2_bringup/params/nav2_params.yaml').read_text())
    navigation=cfg.get('navigation',{})
    normal_wait=bool(cfg.get('normal_planner_wait',{}).get('enabled',False))
    ns = cfg['robot_id']
    base, odom = f'{ns}/base_link', f'{ns}/odom'
    for section in p.values():
        if 'ros__parameters' in section:
            section['ros__parameters'].update(use_sim_time=True, enable_stamped_cmd_vel=False)
    bt = p['bt_navigator']['ros__parameters']
    bt.update(global_frame='map', robot_base_frame=base, odom_topic='odom',
              default_nav_to_pose_bt_xml=str(root/'config'/('navigation_wait.xml' if normal_wait else 'navigation.xml')),
              navigators=['navigate_to_pose'])
    bt.update(navigation.get('bt_navigator',{}))
    c = p['controller_server']['ros__parameters']
    c['general_goal_checker'].update(xy_goal_tolerance=0.08, yaw_goal_tolerance=0.08)
    c['progress_checker'].update(required_movement_radius=0.08, movement_time_allowance=20.0)
    c['FollowPath'] = dict(plugin='dwb_core::DWBLocalPlanner', debug_trajectory_details=False,
        min_vel_x=0.0, min_vel_y=0.0, max_vel_x=0.35, max_vel_y=0.0,
        max_vel_theta=0.6, min_speed_xy=0.0, max_speed_xy=0.35, min_speed_theta=0.0,
        acc_lim_x=0.4, acc_lim_y=0.0, acc_lim_theta=0.8,
        decel_lim_x=-0.4, decel_lim_y=0.0, decel_lim_theta=-0.8,
        vx_samples=16, vy_samples=1, vtheta_samples=24, sim_time=1.5,
        linear_granularity=0.05, angular_granularity=0.025, transform_tolerance=0.3,
        xy_goal_tolerance=0.08, trans_stopped_velocity=0.02,
        short_circuit_trajectory_evaluation=True, stateful=True,
        critics=['RotateToGoal','Oscillation','BaseObstacle','GoalAlign','PathAlign','PathDist','GoalDist'],
        **{'BaseObstacle.scale':0.02, 'PathAlign.scale':24.0, 'GoalAlign.scale':20.0,
           'PathAlign.forward_point_distance':0.1, 'GoalAlign.forward_point_distance':0.1,
           'PathDist.scale':24.0, 'GoalDist.scale':20.0, 'RotateToGoal.scale':32.0,
           'RotateToGoal.slowing_factor':5.0, 'RotateToGoal.lookahead_time':-1.0})
    c['general_goal_checker'].update(navigation.get('approach_goal_checker',{}))
    c['FollowPath'].update(navigation.get('controller',{}))
    if cfg.get('drive_model')=='mecanum_4wd':
        # Jazzy's stock y threshold (0.5m/s) would erase this robot's entire vy range.
        # Reuse the existing x deadband, not a new commissioned tolerance.
        c['min_y_velocity_threshold']=c.get('min_x_velocity_threshold',0.)
        lateral=c['FollowPath']
        if not (lateral['min_vel_y']<0<lateral['max_vel_y'] and lateral['acc_lim_y']>0>lateral['decel_lim_y'] and lateral['vy_samples']>1):
            raise ValueError('Mecanum DWB must sample both lateral directions with acceleration limits')
    if navigation.get('full_footprint',False):
        if 'ObstacleFootprint' not in c['FollowPath']['critics']:c['FollowPath']['critics'].insert(3,'ObstacleFootprint')
        c['FollowPath'].setdefault('ObstacleFootprint.scale',0.02)
    p['planner_server']['ros__parameters']['GridBased'].update(use_astar=True, allow_unknown=False, tolerance=0.05)
    # The static map is the *only* permitted center corridor in this isolated test.
    # It is not a general fleet reservation rasterizer or a sensor obstacle map.
    for key, frame in [('local_costmap',odom), ('global_costmap','map')]:
        cm = p[key][key]['ros__parameters']
        cm.update(use_sim_time=True, global_frame=frame, robot_base_frame=base,
                  rolling_window=False, width=6, height=4, origin_x=-1.5, origin_y=-2.0,
                  footprint=str(cfg['footprint_m']), robot_radius=0.0,
                  plugins=['static_layer','inflation_layer'], always_send_full_costmap=True)
        cm.update({k:v for k,v in navigation.get(key,{}).items() if k!='inflation_layer'})
        cm['static_layer'].update(map_topic=f'/{ns}/map', map_subscribe_transient_local=True)
        if cfg.get('lidar',{}).get('enabled',False):
            scan_range=cfg['lidar'].get('obstacle_range_m',{});scan_range=float(scan_range.get('value',7.) if isinstance(scan_range,dict) else scan_range)
            if not 0<scan_range<=64.:raise ValueError('LiDAR obstacle range must fit the native sensor range')
            cm['plugins']=['static_layer','obstacle_layer','inflation_layer']
            cm['obstacle_layer']=dict(plugin='nav2_costmap_2d::ObstacleLayer',enabled=True,footprint_clearing_enabled=True,observation_sources='front rear',combination_method=1,
                **{label:dict(topic=f'/{ns}/lidar_{label}/scan',data_type='LaserScan',marking=True,clearing=True,inf_is_valid=False,min_obstacle_height=0.,max_obstacle_height=2.,obstacle_min_range=.05,obstacle_max_range=scan_range,raytrace_min_range=.05,raytrace_max_range=scan_range) for label in ['front','rear']})
            cm['update_frequency']=20.;cm['publish_frequency']=5.;cm['always_send_full_costmap']=True
        cm['inflation_layer'].update(inflation_radius=0.5, cost_scaling_factor=5.0)
        cm['inflation_layer'].update(navigation.get(key,{}).get('inflation_layer',{}))
    p['map_server'] = {'ros__parameters':dict(use_sim_time=True, yaml_filename=str(out/'map.yaml'))}
    params = out/'nav2.yaml'
    params.write_text(yaml.safe_dump({ns:p}))
    nodes = ['map_server','planner_server','controller_server','bt_navigator']
    packages = ['nav2_map_server','nav2_planner','nav2_controller','nav2_bt_navigator']
    if normal_wait:
        p['behavior_server']={'ros__parameters':dict(use_sim_time=True,enable_stamped_cmd_vel=False,
            local_frame=odom,global_frame='map',robot_base_frame=base,transform_tolerance=.3,
            local_costmap_topic='local_costmap/costmap_raw',global_costmap_topic='global_costmap/costmap_raw',
            local_footprint_topic='local_costmap/published_footprint',global_footprint_topic='global_costmap/published_footprint',
            behavior_plugins=['wait'],wait={'plugin':'nav2_behaviors::Wait'})}
        c['publish_zero_velocity']=True
        # Only the standard Wait action is exposed; final cmd_vel stays in executor.
        nodes.insert(3,'behavior_server');packages.insert(3,'nav2_behaviors')
        params.write_text(yaml.safe_dump({ns:p}))
    actions = [Node(package=pkg, executable=name, name=name, namespace=ns,
                    parameters=[str(params)], output='screen',
                    remappings=[('cmd_vel','cmd_vel_nav'),('/tf','/tf'),('/tf_static','/tf_static')])
               for pkg,name in zip(packages,nodes)]
    actions.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager', namespace=ns,
        parameters=[dict(use_sim_time=True, autostart=True, node_names=nodes)], output='screen'))
    return LaunchDescription(actions)
