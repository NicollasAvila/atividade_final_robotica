from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='tb3_poi_navigator',
            executable='poi_navigator',
            name='poi_navigator',
            output='screen',
            parameters=[{'use_sim_time': True}],
        ),
    ])
