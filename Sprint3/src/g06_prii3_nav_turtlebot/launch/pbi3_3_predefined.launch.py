import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    pkg_sim = get_package_share_directory('g06_prii3_nav_turtlebot')

    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg_sim, 'launch', 'pbi3_2_guided.launch.py'))
        ),
        TimerAction(
            period=8.0,
            actions=[
                Node(
                    package='g06_prii3_nav_turtlebot',
                    executable='predefined_navigation',
                    name='predefined_navigation',
                    output='screen',
                    parameters=[{'use_sim_time': True}]
                )
            ]
        )
    ])
