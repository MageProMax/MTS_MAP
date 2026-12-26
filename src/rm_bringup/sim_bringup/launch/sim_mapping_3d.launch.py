import os

import launch
import launch_ros
from ament_index_python.packages import get_package_share_directory
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Scan the Gazebo world with FAST-LIO and save it through PGO."""
    sim_path = get_package_share_directory('rm_bnrobot_sim')

    default_world = os.path.join(sim_path, 'world', 'custom_room.world')
    default_model = os.path.join(
        sim_path, 'urdf', 'bngu_sentinel', 'bnbot.urdf.xacro')

    declared_arguments = [
        launch.actions.DeclareLaunchArgument(
            'world', default_value=default_world),
        launch.actions.DeclareLaunchArgument(
            'model', default_value=default_model),
        launch.actions.DeclareLaunchArgument(
            'gui', default_value='true'),
        launch.actions.DeclareLaunchArgument(
            'use_rviz', default_value='true'),
        launch.actions.DeclareLaunchArgument(
            'initial_pose_x', default_value='-1.96'),
        launch.actions.DeclareLaunchArgument(
            'initial_pose_y', default_value='-1.85'),
        launch.actions.DeclareLaunchArgument(
            'initial_pose_yaw', default_value='0.0'),
    ]

    gazebo = launch.actions.IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(sim_path, 'launch', 'gazebo_sim.launch.py')),
        launch_arguments={
            'world': LaunchConfiguration('world'),
            'model': LaunchConfiguration('model'),
            'gui': LaunchConfiguration('gui'),
            'initial_pose_x': LaunchConfiguration('initial_pose_x'),
            'initial_pose_y': LaunchConfiguration('initial_pose_y'),
            'initial_pose_yaw': LaunchConfiguration('initial_pose_yaw'),
            # Semantic publishers are not needed while acquiring geometry.
            'enable_semantic_ground_truth': 'false',
        }.items(),
    )

    lio_config = PathJoinSubstitution(
        [FindPackageShare('rm_bnrobot_nav'), 'config', 'lio_sim.yaml'])
    fast_lio = launch_ros.actions.Node(
        package='fastlio2',
        namespace='fastlio2',
        executable='lio_node',
        name='lio_node',
        output='screen',
        parameters=[{
            'config_path': lio_config,
            'use_sim_time': True,
        }],
    )

    pgo_config = PathJoinSubstitution(
        [FindPackageShare('pgo'), 'config', 'pgo.yaml'])
    pgo = launch_ros.actions.Node(
        package='pgo',
        namespace='pgo',
        executable='pgo_node',
        name='pgo_node',
        output='screen',
        parameters=[{
            'config_path': pgo_config,
            'use_sim_time': True,
        }],
    )

    pgo_rviz_config = PathJoinSubstitution(
        [FindPackageShare('pgo'), 'rviz', 'pgo.rviz'])
    rviz = launch_ros.actions.Node(
        package='rviz2',
        executable='rviz2',
        name='mapping_rviz',
        output='screen',
        arguments=['-d', pgo_rviz_config],
        parameters=[{'use_sim_time': True}],
        condition=launch.conditions.IfCondition(
            LaunchConfiguration('use_rviz')),
    )

    return launch.LaunchDescription(declared_arguments + [
        gazebo,
        launch.actions.TimerAction(period=3.0, actions=[fast_lio]),
        launch.actions.TimerAction(period=8.0, actions=[pgo, rviz]),
    ])
