import os
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    """
    Launch file for nav_plan_node
    Starts the behavior tree navigation planner
    """
    
    nav_plan_node = Node(
        package='nav_plan',
        executable='nav_plan_node',
        name='nav_plan_node',
        output='screen',
        emulate_tty=True,
        parameters=[],
    )

    return LaunchDescription([
        nav_plan_node,
    ])
