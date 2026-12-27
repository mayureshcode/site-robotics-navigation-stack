"""Navigation with preview by default and supervised Pi commissioning.
External I/O supplies sensors, safety and wheel feedback. Pi v2 owns calibrated
mounts through robot_state_publisher. Legacy/simulation TF stays external.
"""
import atexit
import math
import secrets
import json, os, re, shutil, tempfile
from pathlib import Path
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from niihan_bringup.timing_config import load_profile, simulation_overlay
from niihan_description.robot_model import load_model
from niihan_slam.pi_config import load_pi, remaps
from niihan_slam.tuning import load_tuning, apply_nav, ekf_parameters, check_glim
from niihan_slam.map_store import current_map, environment_directory, checkpoint_identity


def stack(context):
    arg=lambda name: LaunchConfiguration(name).perform(context)
    sim=arg('use_sim_time').lower()=='true'
    if arg('timing_diagnostics') not in ('', 'true', 'false'):
        raise ValueError('timing_diagnostics must be true or false')
    diagnostics = arg('timing_diagnostics') == 'true'
    industrial=arg('industrial_mode').lower()=='true'
    hardened=industrial
    if industrial and (arg('dashboard').lower()!='true' or not os.environ.get('NIIHAN_API_SECURITY_CONFIG') or not os.environ.get('NIIHAN_API_STATE_DIR')):
        raise ValueError('Industrial preview requires secured dashboard and persistent API state')
    share=Path(get_package_share_directory('niihan_slam'))
    industrial_base = share/'config/nav2_dynamic_avoidance_jazzy.yaml'
    pi = Path(arg('pi_config_dir')).expanduser().resolve() if arg('pi_config_dir') else None
    model = arg('robot_model_urdf')
    if sim and model:
        raise ValueError('Simulation already owns the robot description')
    topics, overrides = {}, {}
    if pi:
        if sim or not industrial or arg('nav2_autostart').lower() != 'false':
            raise ValueError('Pi v2 requires industrial hardware clock and manual Nav2 activation')
        for key in ('glim_config_dir', 'site_identity_file', 'timing_config_dir', 'tuning_dir',
                    'nav2_config', 'navigation_scan_topic', 'cloud_topic', 'timing_diagnostics',
                    'guard_status_topic'):
            if arg(key):
                raise ValueError(f'{key} conflicts with pi_config_dir. Edit the host files instead')
        topics, overrides, tuning = load_pi(pi, industrial_base)
        scan_topic = topics['scan']
        calibration, identity = pi/'glim', pi/'site_identity.txt'
        timing_dir, tuning_path = str(pi/'bringup'), pi/'tuning'
        diagnostics = overrides['motion_gateway']['timing_diagnostics']
        model = Path(model or pi/'robot/robot_model.urdf.xacro').resolve()
        if not model.is_relative_to((pi/'robot').resolve()):
            raise ValueError('Pi robot_model_urdf must be under the mounted robot directory')
    else:
        scan_topic = arg('navigation_scan_topic') or '/scan'
        calibration=Path(arg('glim_config_dir')).expanduser().resolve()
        identity=Path(arg('site_identity_file')).expanduser().resolve()
        timing_dir = str(Path(arg("timing_config_dir")).expanduser().resolve()) if arg("timing_config_dir") else str(
            Path(get_package_share_directory("niihan_bringup")) / "config")
    if arg('use_sim_time').lower() not in ('true','false'): raise ValueError('use_sim_time must be true or false')
    if os.environ.get('ROS_DISTRO')!='jazzy': raise RuntimeError('This integration preview requires ROS 2 Jazzy')
    try:
        profile = load_profile(timing_dir, sim)
    except (OSError, ValueError, yaml.YAMLError, OverflowError) as exc:
        raise ValueError(f'Invalid timing profile in {timing_dir}: {exc}') from exc
    operating = 'simulation' if sim else profile['operating_mode']
    commissioning = operating == 'hardware_commissioning'
    if commissioning and not pi:
        raise ValueError('Commissioning requires secured pi_config_dir and the calibrated Pi model')
    # One launch only. Never place the key in ROS parameters, argv or persisted files.
    private_env = {'NIIHAN_COMMISSION_SESSION': secrets.token_hex(32)} if commissioning else {}
    if not pi:
        tuning_path=Path(arg('tuning_dir')).expanduser() if arg('tuning_dir') else share/'tuning'
        tuning=load_tuning(tuning_path,sim,arg('cloud_topic') or '/niihan/raw/lidar/points',
                           scan_topic,arg('nav2_config') if industrial else '')
    od=tuning['odometry']
    ek=tuning['ekf']
    sensors=tuning['sensor_params']
    cloud=sensors['cloud_topic']
    desc=Path(get_package_share_directory('niihan_description'))
    env=arg('environment_id')
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_.-]{0,63}',env): raise ValueError('Invalid environment_id')
    for name in ('config.json','config_ros.json','config_sensors.json'):
        if not (calibration/name).is_file(): raise ValueError('Missing calibrated GLIM configuration: '+name)
    if not identity.is_file(): raise ValueError('Provide a site identity / calibration manifest file; use a new environment_id when it changes')
    # Reject an invalid model before reserving a persistent site/map identity.
    if model:
        calibrated = check_glim(calibration, False)
        xml, edges = load_model(model, calibrated)
    directory=environment_directory(arg('map_directory'),env,identity)
    mode=arg('mode'); map_file=arg('map_file')
    if mode=='auto':
        map_file=map_file or current_map(directory)
        mode='localization' if map_file else 'mapping'
    if mode=='localization':
        map_file=map_file or current_map(directory)
        if not map_file or not Path(map_file).is_file(): raise ValueError('No valid saved map')
        if industrial:
            verified=current_map(directory)
            if not verified or Path(map_file).resolve()!=Path(verified).resolve():
                raise ValueError('Hardened mode loads only the checksum-verified current checkpoint')
        checkpoint_identity(map_file,directory,env,industrial)
    elif mode!='mapping': raise ValueError('mode must be auto, mapping or localization')
    config_root=Path(tempfile.mkdtemp(prefix='niihan-nav-preview-'))
    cfg=config_root/'glim'
    try:
        shutil.copytree(calibration,cfg,ignore=shutil.ignore_patterns('*.yaml', '*.yml'))
        lidar_imu=check_glim(cfg,mode=='mapping')
        p=cfg/'config_ros.json'; data=json.loads(p.read_text()); ros=data['glim_ros']
        description = None
        if model:
            from launch.actions import Shutdown
            from launch_ros.parameter_descriptions import ParameterValue
            if lidar_imu != calibrated:
                raise ValueError('GLIM calibration changed during preflight. Restart with consistent files')
            description = Node(package='robot_state_publisher', executable='robot_state_publisher',
                               name='robot_state_publisher', output='screen',
                               parameters=[{'use_sim_time': False,
                                            'robot_description': ParameterValue(xml, value_type=str)}],
                               on_exit=[Shutdown(reason='Robot description publisher exited')])
        # Private GLIM TF must match the measurement stamp exactly. Preserve the
        # profile's forward dating only on the baseline public TF edges.
        offset=float(ros['tf_time_offset']) if od['mode']=='glim' else 0.0
        if pi and any(key in ros for key in ('imu_topic', 'points_topic')):
            print('Legacy GLIM input topic keys are inactive. Pi topics.yaml supplies both inputs.', flush=True)
        ros.update(imu_topic=sensors['imu_topic'],points_topic=cloud,tf_time_offset=0.0)
        if mode=='localization': ros.update(enable_local_mapping=False,enable_global_mapping=False,map_frame_id='lio_map')
        p.write_text(json.dumps(data,indent=2))
        param_path=Path(arg('nav2_config')).expanduser() if arg('nav2_config') else share/'config'/'nav2_3d_jazzy.yaml'
        if industrial:
            param_path=industrial_base
        params=yaml.safe_load(param_path.read_text())
        if industrial or arg('tuning_dir') or not arg('nav2_config'):
            apply_nav(params,tuning)
        def clock_rewrite(d):
            if isinstance(d,dict):
                for k,v in d.items():
                    if k=='use_sim_time': d[k]=sim
                    elif isinstance(v,str) and v=='/scan': d[k]=scan_topic
                    elif pi and isinstance(v,str) and v=='/cliff_scan': d[k]=topics['cliff_scan']
                    else: clock_rewrite(v)
        clock_rewrite(params)
        if sim:
            simulation_overlay(profile, params, cfg)
        cm=params['collision_monitor']['ros__parameters']
        cm.update(cmd_vel_in_topic='/niihan/cmd_vel/selected',cmd_vel_out_topic='/niihan/cmd_vel/safe',enable_stamped_cmd_vel=False)
        params['planner_server']['ros__parameters']['GridBased']['allow_unknown']=False
        if hardened:
            params['behavior_server']['ros__parameters']['behavior_plugins']=['wait']
        generated=config_root/'nav2.yaml'; generated.write_text(yaml.safe_dump(params,sort_keys=False))
        clock={'use_sim_time':sim}
        def node(package,executable,name,p=None,**kwargs):
            routes=[('/niihan/wheel/odom',od['wheel_topic']),('/niihan/imu/data',sensors['imu_topic'])]
            if name in ('glim_ros','lio_tf_filter'):
                routes.append(('/glim_ros/odom',od['glim_topic']))
            if name in ('local_ekf','lio_tf_filter'):
                routes.append(('/odometry/filtered',od['filtered_topic']))
            if pi:
                routes = remaps(topics)
            if commissioning and name in ('motion_gateway', 'niihan_dashboard_node'):
                kwargs['additional_env'] = private_env.copy()
            if model and name == 'lio_tf_filter':
                kwargs['on_exit'] = [Shutdown(reason='Odometry authority exited')]
            kwargs['remappings'] = [(a,b) for a,b in routes if a!=b] + list(kwargs.get('remappings',[]))
            if scan_topic != '/scan':
                kwargs['remappings'] = [('/scan',scan_topic)] + list(kwargs.get('remappings',[]))
            if name in overrides:
                params_for_node = dict((p or [{}])[0])
                collisions = params_for_node.keys() & overrides[name].keys()
                if collisions:
                    raise ValueError(f'Duplicate launch and ros_nodes.yaml keys for {name}: {collisions}')
                p = [dict(params_for_node, **overrides[name])]
            return Node(package=package,executable=executable,name=name,output='screen',parameters=[clock]+(p or []),**kwargs)
        router={k:v for k,v in od.items() if not k.endswith('_topic')}
        router.update({k:v for k,v in ek.items() if k.endswith('_variance')})
        router.update(gyro_scale=float(ros['ang_scale']),imu_offset=float(ros['imu_time_offset']))
        router.update(mapping=mode=='mapping',tf_offset=offset,lidar_imu=list(map(float,lidar_imu)))
        if model:
            router['model_edges'] = ParameterValue(json.dumps(edges), value_type=str)
        sensor = dict(cloud_topic=cloud, min_height=sensors['min_height'],
                      max_height=sensors['max_height'], sync_scan_tf=profile['sync_scan_tf'])
        gateway = {'timing_config_dir':timing_dir,'drive_enabled':False,'require_control_lease':industrial,
                   'require_spatial_policy':industrial,'hardened_mode':hardened}
        routes = [('/niihan/cmd_vel','/niihan/cmd_vel/safe')]
        if commissioning:
            r = tuning['robot_params']
            gateway.update(commissioning=True, footprint_radius=math.hypot(
                max(-r['rear_x'], r['front_x']), max(-r['right_y'], r['left_y'])))
        else:
            routes.append(('/niihan/drive/cmd_vel','/niihan/preview/drive/cmd_vel'))
        dashboard = dict(operating_mode=operating, odometry_mode=od['mode'],
                         autonomy_validated=profile.get('autonomy_validated', False),
                         timing_diagnostics=diagnostics, require_health=True,
                         slam_cloud_topic='/niihan/slam/map_cloud', obstacle_hold_enabled=False,
                         hardened_mode=hardened, guard_status_topic=arg('guard_status_topic') or '/motion_gateway/guard_status')
        if commissioning:
            dashboard['geofence_margin'] = max(.45, gateway['footprint_radius'])
        arbiter = dict(require_estop_state=hardened, commissioning=commissioning,
                       allow_auto=profile.get('autonomy_validated', False))
        if commissioning:
            arbiter['source_timeout'] = profile['limits']['command']
        if not pi:
            sensor.update(gravity_aligned_height=True, scan_frame='base_nav', relay_camera=False)
            gateway.update(timing_diagnostics=diagnostics)
            dashboard.update(pose_max_age=profile['localization']['pose_max_age'] if sim else 1.,
                             arrival_dwell_seconds=1.)
        nodes=[
            node('glim_ros','glim_rosnode','glim_ros',[{'config_path':str(cfg),'dump_on_unload':False}],remappings=[('/tf','/niihan/lio/tf')]),
            node('niihan_slam','tf_filter','lio_tf_filter',[router]),
            node('niihan_slam','map_bridge','slam_map_bridge',[{'mapping':mode=='mapping','output_directory':str(directory),'map_file':str(map_file or ''),'environment_id':env,'require_map_context':industrial,'autosave_period':0.0 if industrial else 60.0}]),
            node('niihan_bringup','sensor_adapter','sensor_adapter',[sensor]),
            node('niihan_description','command_arbiter','command_arbiter',[arbiter],remappings=[('/niihan/cmd_vel','/niihan/cmd_vel/selected'),('/niihan/cmd_vel/nav','/cmd_vel_smoothed')]),
            node('niihan_bringup','health_supervisor','health_supervisor',[{'pi_profile':bool(pi),'hardened_mode':hardened,'require_cliff':hardened and not sim,'require_safety_input':hardened and not sim}]),
            node('niihan_bringup','motion_gateway','motion_gateway',[gateway],remappings=routes),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(str(desc/'launch'/'niihan_navigation.launch.py')),launch_arguments={'use_sim_time':str(sim).lower(),'autostart':arg('nav2_autostart'),'params_file':str(generated),'bt_xml':str(share/'config'/'navigate_to_pose_position_jazzy.xml')}.items())]
        if od['mode']=='ekf':
            # robot_localization advertises /tf even with publish_tf=false.
            # The router already normalizes both inputs to odom/base_nav, so
            # the EKF needs no public dynamic transforms. Isolate its unused
            # broadcaster (and listener) from the guarded Pi TF graph.
            ekf_routes = [('/tf', '/niihan/fusion/unused_tf')] if model else []
            nodes.append(node('robot_localization','ekf_node','local_ekf',[ekf_parameters(ek)],
                              remappings=ekf_routes))
        print(f"Validated tuning {tuning_path}, odometry={od['mode']}, wheel={od['wheel_topic']}, GLIM={od['glim_topic']}, effective Nav2={generated}",flush=True)
        if mode=='localization':
            nodes.append(node('niihan_slam','saved_localizer','saved_map_localizer',[{'map_file':str(map_file),'initial_x':float(arg('initial_x')),'initial_y':float(arg('initial_y')),'initial_yaw':float(arg('initial_yaw')),'cloud_topic':cloud}]))
        if arg('dashboard').lower()=='true':
            nodes.append(node('niihan_dashboard','dashboard_node','niihan_dashboard_node',[dashboard]))
        if description is not None:
            nodes.insert(0, description)
        if pi:
            print(f"Pi topics={pi/'topics.yaml'} nodes={pi/'ros_nodes.yaml'} Nav2 overlay={pi/'nav2/nav2.yaml'}", flush=True)
            print(f"Effective Pi topics={json.dumps(topics, sort_keys=True)}", flush=True)
        print(f"Clock={profile['profile']} timing={timing_dir} GLIM={calibration} identity={identity} "
              f"model={model or 'external TF'} mode={mode} maps={directory}", flush=True)
        print('Route: /cmd_vel_smoothed -> arbiter -> /niihan/cmd_vel/selected -> collision monitor '
              '-> /niihan/cmd_vel/safe -> gateway ->',
              topics['drive_command'] if commissioning else '/niihan/preview/drive/cmd_vel', flush=True)
        # Shutdown events precede child termination. Keep GLIM files until launch exits.
        atexit.register(shutil.rmtree, config_root, ignore_errors=True)
        print(f'NAVIGATION CONFIG VALIDATED mode={operating} startup=disarmed', flush=True)
        if not commissioning:
            print('NAVIGATION INTEGRATION PREVIEW: physical drive disabled; no motor command topic exposed.',flush=True)
        return nodes
    except Exception:
        shutil.rmtree(config_root,ignore_errors=True); raise


def generate_launch_description():
    defaults={'pi_config_dir':'','robot_model_urdf':'','glim_config_dir':'','site_identity_file':'',
              'tuning_dir':os.environ.get('NIIHAN_TUNING_DIR',''),'timing_config_dir':'','timing_diagnostics':'','nav2_autostart':'false','navigation_scan_topic':'','use_sim_time':'false','mode':'mapping','environment_id':'commissioning','map_directory':os.path.expanduser('~/.local/share/niihan-delivery/maps'),'map_file':'','cloud_topic':'','nav2_config':'','initial_x':'0.0','initial_y':'0.0','initial_yaw':'0.0','dashboard':'false','industrial_mode':'false','guard_status_topic':''}
    return LaunchDescription([DeclareLaunchArgument(k,default_value=v) for k,v in defaults.items()]+[OpaqueFunction(function=stack)])
