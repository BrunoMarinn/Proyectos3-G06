import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():
    pkg_sim = get_package_share_directory('g06_prii3_nav_turtlebot')
    pkg_nav2 = get_package_share_directory('turtlebot3_navigation2')

    map_path = os.path.join(pkg_sim, 'maps', 'mapa_f1l3_G06.yaml')
    params_path = os.path.join(pkg_sim, 'config', 'nav2_f1l3.yaml')

    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg_sim, 'launch', 'sim_f1l3.launch.py'))
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg_nav2, 'launch', 'navigation2.launch.py')),
            launch_arguments={
                'use_sim_time': 'true',
                'map': map_path,
                'params_file': params_path
            }.items()
        ),
    ])
