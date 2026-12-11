from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    dashboard_node = Node(
        package='rama_navigation',
        executable='room_nav_dashboard.py',
        name='room_nav_dashboard',
        arguments=[
            '--host', '0.0.0.0',
            '--port', '8080',
            '--auto-cert',
        ],
        output='screen'
    )

    return LaunchDescription([
        dashboard_node
    ])
