"""Navigate the original complete world using the cleaned static maps."""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    maps = Path(__file__).resolve().parent
    scene_parent = maps / 'navigation_scene'
    scene = scene_parent / 'navigation_lab_dynamic'
    bringup = Path(get_package_share_directory('sim_bringup'))
    model_path = os.pathsep.join(filter(None, [str(scene_parent), os.environ.get('GAZEBO_MODEL_PATH', '')]))
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(bringup / 'launch/sim_nav_3d_total.launch.py')),
        launch_arguments={
            'world': str(scene / 'navigation_classic.world'),
            'map': str(maps / 'map.yaml'),
            'pcd_map': str(maps / 'map.pcd'),
            'param_file': LaunchConfiguration('param_file'),
            'lio_config': LaunchConfiguration('lio_config'),
            'navigation_mode': 'prior',
            'initial_pose_x': LaunchConfiguration('initial_pose_x'),
            'initial_pose_y': LaunchConfiguration('initial_pose_y'),
            'initial_pose_yaw': LaunchConfiguration('initial_pose_yaw'),
            'client_action_name': LaunchConfiguration('client_action_name'),
            'perception_yaw_tracking': LaunchConfiguration('perception_yaw_tracking'),
            'gui': LaunchConfiguration('gui'),
            'use_rviz': LaunchConfiguration('use_rviz'),
            'use_ui': LaunchConfiguration('use_ui'),
            'patrol_mode': 'formal',
            'patrol_file': str(maps / 'patrol_formal.yaml'),
            'use_nav_plan': 'true',
            'enable_semantic_ground_truth': 'false',
            'enable_motion_guard': LaunchConfiguration('enable_motion_guard'),
        }.items(),
    )
    people = ExecuteProcess(
        cmd=['/usr/bin/python3', str(scene / 'scene_controller.py'), '--backend', 'classic'],
        output='screen',
        respawn=True,
        respawn_delay=3.0,
    )
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('use_ui', default_value='true'),
        DeclareLaunchArgument('param_file', default_value=str(maps / 'nav2_params_no_mts.yaml')),
        DeclareLaunchArgument('lio_config', default_value=str(maps / 'lio_factory.yaml')),
        DeclareLaunchArgument('initial_pose_x', default_value='-0.8'),
        DeclareLaunchArgument('initial_pose_y', default_value='-17.4'),
        DeclareLaunchArgument('initial_pose_yaw', default_value='0.0'),
        DeclareLaunchArgument('enable_motion_guard', default_value='false'),
        DeclareLaunchArgument('client_action_name', default_value='/navigate_to_pose'),
        DeclareLaunchArgument('perception_yaw_tracking', default_value='false'),
        SetEnvironmentVariable('GAZEBO_MODEL_PATH', model_path),
        navigation,
        people,
    ])
