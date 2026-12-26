"""Independent task stack only: start Gazebo/localization/Nav2 separately.

No provider call, proposal approval, task replay, or motion is triggered here.
Do not run alongside individual memory/navigation/agent launches.
"""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def include(package, filename, arguments):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare(package), 'launch', filename])),
        launch_arguments={key: LaunchConfiguration(value) for key, value in arguments.items()}.items())


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('map_id', default_value='custom_room_v1'),
        DeclareLaunchArgument('scene_topic', default_value='/semantic_sim/ground_truth'),
        DeclareLaunchArgument('require_mts_map', default_value='false'),
        DeclareLaunchArgument('model', default_value=os.environ.get('DEEPSEEK_MODEL', 'deepseek-flash')),
        DeclareLaunchArgument('semantic_db_path', default_value=os.path.expanduser('~/.ros/rm_semantic_memory/semantic.sqlite3')),
        DeclareLaunchArgument('task_db_path', default_value=os.path.expanduser('~/.ros/rm_task_agent/tasks.sqlite3')),
        DeclareLaunchArgument('env_file', default_value=os.path.join(os.getcwd(), '.env')),
        LogInfo(msg='Independent task stack: Gazebo/TF/Nav2 must run separately. Do not start duplicate task nodes. Plans require explicit confirmation.'),
        include('rm_semantic_memory', 'memory.launch.py', {
            'use_sim_time': 'use_sim_time', 'scene_topic': 'scene_topic', 'db_path': 'semantic_db_path'}),
        include('rm_semantic_navigation', 'navigation.launch.py', {
            'use_sim_time': 'use_sim_time', 'map_id': 'map_id', 'scene_topic': 'scene_topic',
            'require_mts_map': 'require_mts_map'}),
        include('rm_task_agent', 'agent.launch.py', {
            'use_sim_time': 'use_sim_time', 'map_id': 'map_id', 'model': 'model',
            'task_db_path': 'task_db_path', 'env_file': 'env_file'}),
    ])
