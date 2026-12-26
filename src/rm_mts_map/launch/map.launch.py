import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    nav=get_package_share_directory('rm_bnrobot_nav')
    mts=get_package_share_directory('rm_mts_map')
    defaults=dict(use_sim_time='true',bundle='',map_yaml=os.path.join(nav,'maps','room.yaml'),
        pcd_map=os.path.join(nav,'maps','pcd','simmap_normal.pcd'),
        annotations=os.path.join(mts,'config','custom_room.yaml'),robot_radius_m='.45',node_spacing_m='1.5',enable_online_semantics='false',
        state_path=os.path.expanduser('~/.ros/rm_mts_map/closures.json'))
    return LaunchDescription([DeclareLaunchArgument(k,default_value=v) for k,v in defaults.items()]+[
        Node(package='rm_mts_map',executable='mts_map_node',output='screen',parameters=[{
            **{k:LaunchConfiguration(k) for k in defaults if k not in ('robot_radius_m','node_spacing_m','enable_online_semantics')},
            'enable_online_semantics':ParameterValue(LaunchConfiguration('enable_online_semantics'),value_type=bool),
            'robot_radius_m':ParameterValue(LaunchConfiguration('robot_radius_m'),value_type=float),
            'node_spacing_m':ParameterValue(LaunchConfiguration('node_spacing_m'),value_type=float)}])])
