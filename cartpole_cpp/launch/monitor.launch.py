from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='cartpole_py',
            executable='fake_plant',
            parameters=[{'amplitude': 0.05}],
            # parametro amplitude = 0.05
        ),
        # secondo Node: state_monitor_cpp
        Node(
            package='cartpole_cpp',
            executable='state_monitor_cpp',
        ),
    ])
