"""Start a consistent MTS/Gazebo/Nav2/task system. No task is auto-approved."""
import json
import os
from pathlib import Path
import tempfile

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, LogInfo, OpaqueFunction, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from rm_mts_map.bundle import build, load_bundle
from rm_mts_map.nav_profile import navigation_profile


def start(context):
    def value(name): return LaunchConfiguration(name).perform(context)
    if value('bundle'):
        model, _ = load_bundle(value('bundle'))
    else:
        model, _ = build(value('map_yaml'), value('pcd_map'), value('annotations'),
                         float(value('robot_radius_m')), float(value('node_spacing_m')))
    if model.map_id != value('map_id'):
        raise ValueError('system map_id differs from the registered MTS map')
    config, budget = navigation_profile(yaml.safe_load(Path(value('param_file')).read_text()), model)
    with tempfile.NamedTemporaryFile('w', prefix='mts-nav2-', suffix='.yaml', delete=False) as output:
        yaml.safe_dump(config, output, sort_keys=False)
        parameters = output.name
    base = dict(gui=value('gui'), use_rviz=value('use_rviz'), navigation_mode='prior',
        use_nav_plan='false', enable_motion_guard='true', enable_semantic_ground_truth='false',
        map=value('map_yaml'), pcd_map=value('pcd_map'), param_file=parameters,
        initial_pose_x=value('initial_pose_x'), initial_pose_y=value('initial_pose_y'),
        initial_pose_yaw=value('initial_pose_yaw'))
    tasks = {key:value(key) for key in ('map_id','bundle','map_yaml','pcd_map','annotations',
        'robot_radius_m','node_spacing_m','state_path','env_file','semantic_db_path','task_db_path')}
    tasks['model'] = value('llm_model')
    tasks['use_sim_time'] = 'true'
    plugin_lib = os.path.join(get_package_prefix('ros2_livox_simulation'),'lib')
    driver_lib = os.path.join(get_package_prefix('livox_ros_driver2'),'lib')
    return [SetEnvironmentVariable('GAZEBO_PLUGIN_PATH', plugin_lib+':'+os.environ.get('GAZEBO_PLUGIN_PATH','')),
        SetEnvironmentVariable('LD_LIBRARY_PATH', plugin_lib+':'+driver_lib+':'+os.environ.get('LD_LIBRARY_PATH','')),
        LogInfo(msg='MTS Nav2 clearance budget: '+json.dumps(budget)+'; params='+parameters),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('sim_bringup'),'launch','sim_nav_3d_total.launch.py')),
            launch_arguments=base.items()),
        GroupAction(scoped=True, actions=[IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('rm_task_agent'),'launch','mts_task_stack.launch.py')),
            launch_arguments=tasks.items())])]


def generate_launch_description():
    nav=get_package_share_directory('rm_bnrobot_nav')
    mts=get_package_share_directory('rm_mts_map')
    bringup=get_package_share_directory('real_bringup')
    defaults=dict(gui='false',use_rviz='false',map_id='custom_room_v1',bundle='',
        map_yaml=os.path.join(nav,'maps','room.yaml'),pcd_map=os.path.join(nav,'maps','pcd','simmap_normal.pcd'),
        annotations=os.path.join(mts,'config','custom_room.yaml'),robot_radius_m='.45',node_spacing_m='1.5',
        param_file=os.path.join(bringup,'config','real_nav2_params_3d.yaml'),
        initial_pose_x='-1.96',initial_pose_y='-1.85',initial_pose_yaw='0.0',
        state_path=os.path.expanduser('~/.ros/rm_mts_map/closures.json'),
        llm_model=os.environ.get('DEEPSEEK_MODEL','deepseek-flash'),env_file=os.path.join(os.getcwd(),'.env'),
        semantic_db_path=os.path.expanduser('~/.ros/rm_semantic_memory/mts.sqlite3'),
        task_db_path=os.path.expanduser('~/.ros/rm_task_agent/mts_tasks.sqlite3'))
    return LaunchDescription([DeclareLaunchArgument(k,default_value=v) for k,v in defaults.items()]+
                             [OpaqueFunction(function=start)])
