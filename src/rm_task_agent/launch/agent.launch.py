import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from rm_task_agent.private_env import load_private_env


def start_agent(context):
    private_env = load_private_env(LaunchConfiguration('env_file').perform(context))
    # A missing/empty file must not silently reuse an unrelated exported key.
    private_env.setdefault('DEEPSEEK_API_KEY', '')
    return [Node(package='rm_task_agent', executable='task_agent_node', output='screen',
                 parameters=[{k: LaunchConfiguration(k) for k in ('use_sim_time', 'map_id', 'model', 'task_db_path','execution_backend')}],
                 additional_env=private_env)]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('execution_backend', default_value='semantic'),
        DeclareLaunchArgument('map_id', default_value='custom_room_v1'),
        DeclareLaunchArgument('model', default_value=os.environ.get('DEEPSEEK_MODEL', 'deepseek-flash')),
        DeclareLaunchArgument('task_db_path', default_value=os.path.expanduser('~/.ros/rm_task_agent/tasks.sqlite3')),
        DeclareLaunchArgument('env_file', default_value=os.path.join(os.getcwd(), '.env')),
        OpaqueFunction(function=start_agent),
    ])
