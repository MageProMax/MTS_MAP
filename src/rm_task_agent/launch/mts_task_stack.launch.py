"""MTS + memory + risk + checked executor + agent; no automatic task or motion."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    mts=get_package_share_directory('rm_mts_map')
    nav=get_package_share_directory('rm_bnrobot_nav')
    agent=get_package_share_directory('rm_task_agent')
    defaults=dict(use_sim_time='true',map_id='custom_room_v1',bundle='',
        map_yaml=os.path.join(nav,'maps','room.yaml'),pcd_map=os.path.join(nav,'maps','pcd','simmap_normal.pcd'),
        annotations=os.path.join(mts,'config','custom_room.yaml'),robot_radius_m='.45',node_spacing_m='1.5',
        state_path=os.path.expanduser('~/.ros/rm_mts_map/closures.json'),
        model=os.environ.get('DEEPSEEK_MODEL','deepseek-flash'),env_file=os.path.join(os.getcwd(),'.env'),
        semantic_db_path=os.path.expanduser('~/.ros/rm_semantic_memory/mts.sqlite3'),
        task_db_path=os.path.expanduser('~/.ros/rm_task_agent/mts_tasks.sqlite3'))
    map_args={k:LaunchConfiguration(k) for k in ('use_sim_time','bundle','map_yaml','pcd_map','annotations','robot_radius_m','node_spacing_m','state_path')}
    task_args={k:LaunchConfiguration(k) for k in ('use_sim_time','map_id','model','env_file','semantic_db_path','task_db_path')}
    task_args.update(scene_topic='/mts_map/scene',require_mts_map='true')
    return LaunchDescription([DeclareLaunchArgument(k,default_value=v) for k,v in defaults.items()]+[
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(mts,'launch','map.launch.py')),launch_arguments=map_args.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(agent,'launch','task_stack.launch.py')),launch_arguments=task_args.items())])
