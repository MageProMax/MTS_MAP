from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('map_id', default_value='custom_room_v1'),
        DeclareLaunchArgument('scene_topic', default_value='/semantic_sim/ground_truth'),
        DeclareLaunchArgument('require_mts_map', default_value='false'),
        DeclareLaunchArgument('path_diagnostics_dir', default_value=''),
        Node(package='rm_semantic_navigation', executable='semantic_risk_node',
             output='screen', parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time'),
                 'map_id': LaunchConfiguration('map_id'), 'scene_topic': LaunchConfiguration('scene_topic')}]),
        Node(package='rm_semantic_navigation', executable='semantic_navigation_node',
             output='screen', parameters=[{
                 'use_sim_time': LaunchConfiguration('use_sim_time'),
                 'map_id': LaunchConfiguration('map_id'),
                 'require_mts_map': LaunchConfiguration('require_mts_map'),
                 'path_diagnostics_dir': LaunchConfiguration('path_diagnostics_dir'),
             }]),
    ])
