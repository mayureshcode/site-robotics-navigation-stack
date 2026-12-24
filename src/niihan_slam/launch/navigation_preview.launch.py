"""Navigation-only integration preview. Physical motor output is always disabled.
External I/O must supply calibrated TF, LiDAR, IMU, drive health and wheel odometry.
No Gazebo, old motor bridge or robot description is launched here.
"""
import json, os, re, shutil, tempfile
from pathlib import Path
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from niihan_bringup.timing_config import load_profile, simulation_overlay
from niihan_slam.tuning import load_tuning, apply_nav, ekf_parameters, check_glim
from niihan_slam.map_store import current_map, environment_directory, checkpoint_identity


def stack(context):
    arg=lambda name: LaunchConfiguration(name).perform(context)
    sim=arg('use_sim_time').lower()=='true'
    if arg('timing_diagnostics') not in ('true', 'false'):
        raise ValueError('timing_diagnostics must be true or false')
    diagnostics = arg('timing_diagnostics') == 'true'
    industrial=arg('industrial_mode').lower()=='true'
    hardened=industrial
    if industrial and (arg('dashboard').lower()!='true' or not os.environ.get('NIIHAN_API_SECURITY_CONFIG') or not os.environ.get('NIIHAN_API_STATE_DIR')):
        raise ValueError('Industrial preview requires secured dashboard and persistent API state')
    scan_topic=arg('navigation_scan_topic')
    if not scan_topic.startswith('/'):
        raise ValueError('Use an absolute scan topic')
    if arg('use_sim_time').lower() not in ('true','false'): raise ValueError('use_sim_time must be true or false')
    if os.environ.get('ROS_DISTRO')!='jazzy': raise RuntimeError('This integration preview requires ROS 2 Jazzy')
    timing_dir = str(Path(arg("timing_config_dir")).expanduser().resolve()) if arg("timing_config_dir") else str(
        Path(get_package_share_directory("niihan_bringup")) / "config")
    profile = load_profile(timing_dir, sim)
    share=Path(get_package_share_directory('niihan_slam'))
    tuning_path=Path(arg('tuning_dir')).expanduser() if arg('tuning_dir') else share/'tuning'
    # In industrial mode a custom file is always a constrained tuning overlay.
    tuning=load_tuning(tuning_path,sim,arg('cloud_topic'),scan_topic,arg('nav2_config') if industrial else '')
    od=tuning['odometry']
    ek=tuning['ekf']
    sensors=tuning['sensor_params']
    cloud=sensors['cloud_topic']
    desc=Path(get_package_share_directory('niihan_description'))
    env=arg('environment_id')
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_.-]{0,63}',env): raise ValueError('Invalid environment_id')
    calibration=Path(arg('glim_config_dir')).expanduser().resolve()
    for name in ('config.json','config_ros.json','config_sensors.json'):
        if not (calibration/name).is_file(): raise ValueError('Missing calibrated GLIM configuration: '+name)
    identity=Path(arg('site_identity_file')).expanduser().resolve()
    if not identity.is_file(): raise ValueError('Provide a site identity / calibration manifest file; use a new environment_id when it changes')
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
    def cleanup(_context): shutil.rmtree(config_root,ignore_errors=True); return []
    try:
        shutil.copytree(calibration,cfg)
        lidar_imu=check_glim(cfg,mode=='mapping')
        p=cfg/'config_ros.json'; data=json.loads(p.read_text()); ros=data['glim_ros']
        # Private GLIM TF must match the measurement stamp exactly. Preserve the
        # profile's forward dating only on the baseline public TF edges.
        offset=float(ros['tf_time_offset']) if od['mode']=='glim' else 0.0
        ros.update(imu_topic=sensors['imu_topic'],points_topic=cloud,tf_time_offset=0.0)
        if mode=='localization': ros.update(enable_local_mapping=False,enable_global_mapping=False,map_frame_id='lio_map')
        p.write_text(json.dumps(data,indent=2))
        param_path=Path(arg('nav2_config')).expanduser() if arg('nav2_config') else share/'config'/'nav2_3d_jazzy.yaml'
        if industrial:
            param_path=share/'config'/'nav2_dynamic_avoidance_jazzy.yaml'
        params=yaml.safe_load(param_path.read_text())
        if industrial or arg('tuning_dir') or not arg('nav2_config'):
            apply_nav(params,tuning)
        def clock_rewrite(d):
            if isinstance(d,dict):
                for k,v in d.items():
                    if k=='use_sim_time': d[k]=sim
                    elif isinstance(v,str) and v=='/scan': d[k]=scan_topic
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
            kwargs['remappings'] = [(a,b) for a,b in routes if a!=b] + list(kwargs.get('remappings',[]))
            if scan_topic != '/scan':
                kwargs['remappings'] = [('/scan',scan_topic)] + list(kwargs.get('remappings',[]))
            return Node(package=package,executable=executable,name=name,output='screen',parameters=[clock]+(p or []),**kwargs)
        router={k:v for k,v in od.items() if not k.endswith('_topic')}
        router.update({k:v for k,v in ek.items() if k.endswith('_variance')})
        router.update(gyro_scale=float(ros['ang_scale']),imu_offset=float(ros['imu_time_offset']))
        router.update(mapping=mode=='mapping',tf_offset=offset,lidar_imu=list(map(float,lidar_imu)))
        nodes=[RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
            node('glim_ros','glim_rosnode','glim_ros',[{'config_path':str(cfg),'dump_on_unload':False}],remappings=[('/tf','/niihan/lio/tf')]),
            node('niihan_slam','tf_filter','lio_tf_filter',[router]),
            node('niihan_slam','map_bridge','slam_map_bridge',[{'mapping':mode=='mapping','output_directory':str(directory),'map_file':str(map_file or ''),'environment_id':env,'require_map_context':industrial,'autosave_period':0.0 if industrial else 60.0}]),
            node('niihan_bringup','sensor_adapter','sensor_adapter',[{'cloud_topic':cloud,'min_height':sensors['min_height'],'max_height':sensors['max_height'],'gravity_aligned_height':True,'sync_scan_tf':profile['sync_scan_tf'],'scan_frame':'base_nav','relay_camera':False}]),
            node('niihan_description','command_arbiter','command_arbiter',[{'require_estop_state':hardened}],remappings=[('/niihan/cmd_vel','/niihan/cmd_vel/selected'),('/niihan/cmd_vel/nav','/cmd_vel_smoothed')]),
            node('niihan_bringup','health_supervisor','health_supervisor',[{'hardened_mode':hardened,'require_cliff':hardened and not sim,'require_safety_input':hardened and not sim}]),
            # Hard-coded false until physical safety and closed-loop validation are approved.
            node('niihan_bringup','motion_gateway','motion_gateway',[{'timing_config_dir':timing_dir,'timing_diagnostics':diagnostics,'drive_enabled':False,'require_control_lease':industrial,'require_spatial_policy':industrial,'hardened_mode':hardened}],remappings=[('/niihan/cmd_vel','/niihan/cmd_vel/safe'),('/niihan/drive/cmd_vel','/niihan/preview/drive/cmd_vel')]),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(str(desc/'launch'/'niihan_navigation.launch.py')),launch_arguments={'use_sim_time':str(sim).lower(),'autostart':arg('nav2_autostart'),'params_file':str(generated),'bt_xml':str(share/'config'/'navigate_to_pose_position_jazzy.xml')}.items())]
        if od['mode']=='ekf':
            nodes.append(node('robot_localization','ekf_node','local_ekf',[ekf_parameters(ek)]))
        print(f"Validated tuning {tuning_path}, odometry={od['mode']}, wheel={od['wheel_topic']}, GLIM={od['glim_topic']}, effective Nav2={generated}",flush=True)
        if mode=='localization':
            nodes.append(node('niihan_slam','saved_localizer','saved_map_localizer',[{'map_file':str(map_file),'initial_x':float(arg('initial_x')),'initial_y':float(arg('initial_y')),'initial_yaw':float(arg('initial_yaw')),'cloud_topic':cloud}]))
        if arg('dashboard').lower()=='true':
            nodes.append(node('niihan_dashboard','dashboard_node','niihan_dashboard_node',[{'pose_max_age':profile['localization']['pose_max_age'] if sim else 1.0,'timing_diagnostics':diagnostics,'require_health':True,'slam_cloud_topic':'/niihan/slam/map_cloud','arrival_dwell_seconds':1.0,'obstacle_hold_enabled':False,'hardened_mode':hardened,'guard_status_topic':arg('guard_status_topic')}]))
        print('NAVIGATION INTEGRATION PREVIEW: physical drive disabled; no motor command topic exposed.',flush=True)
        return nodes
    except Exception:
        shutil.rmtree(config_root,ignore_errors=True); raise


def generate_launch_description():
    defaults={'tuning_dir':os.environ.get('NIIHAN_TUNING_DIR',''),'timing_config_dir':'','timing_diagnostics':'false','nav2_autostart':'false','navigation_scan_topic':'/scan','use_sim_time':'false','mode':'mapping','environment_id':'commissioning','map_directory':os.path.expanduser('~/.local/share/niihan-delivery/maps'),'map_file':'','cloud_topic':'/niihan/raw/lidar/points','nav2_config':'','initial_x':'0.0','initial_y':'0.0','initial_yaw':'0.0','dashboard':'false','industrial_mode':'false','guard_status_topic':'/motion_gateway/guard_status'}
    return LaunchDescription([DeclareLaunchArgument('glim_config_dir'),DeclareLaunchArgument('site_identity_file')]+[DeclareLaunchArgument(k,default_value=v) for k,v in defaults.items()]+[OpaqueFunction(function=stack)])
