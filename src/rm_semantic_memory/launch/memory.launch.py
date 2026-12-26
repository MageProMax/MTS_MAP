import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('scene_topic', default_value='/semantic_sim/ground_truth'),
        DeclareLaunchArgument('db_path', default_value=os.path.expanduser('~/.ros/rm_semantic_memory/semantic.sqlite3')),
        Node(package='rm_semantic_memory', executable='semantic_memory_node',
             output='screen', parameters=[{
                 'use_sim_time': LaunchConfiguration('use_sim_time'),
                 'scene_topic': LaunchConfiguration('scene_topic'),
                 'db_path': LaunchConfiguration('db_path'),
             }]),
    ])
