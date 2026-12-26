from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import sys


def generate_launch_description():
    params = {'use_sim_time': LaunchConfiguration('use_sim_time'),
              'map_id': LaunchConfiguration('map_id')}
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('map_id', default_value='custom_room_v1'),
        DeclareLaunchArgument('detector', default_value='hog'),
        DeclareLaunchArgument('model_path', default_value=''),
        DeclareLaunchArgument('device', default_value='cpu'),
        DeclareLaunchArgument('confidence', default_value='0.35'),
        DeclareLaunchArgument('python_executable', default_value=sys.executable),
        Node(package='rm_visual_perception', executable='rgbd_observer',
             prefix=LaunchConfiguration('python_executable'),
             parameters=[params, {k: LaunchConfiguration(k) for k in
                         ('detector', 'model_path', 'device', 'confidence')}], output='screen'),
        Node(package='rm_visual_perception', executable='visual_scene_bridge',
             parameters=[params], output='screen'),
    ])
