import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, GroupAction,
                            IncludeLaunchDescription, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

# PBI 4.2 en simulacion: ruta por los ArUco SOLO con odometria (Nav2, sin camara).
# Uso:  ros2 launch ./odom_sim.launch.py              (con RViz)
#       ros2 launch ./odom_sim.launch.py rviz:=false

AQUI = os.path.dirname(os.path.abspath(__file__))  # carpeta Sprint4


def generate_launch_description():
    pkg = get_package_share_directory('eurobot_gazebo')
    mundo = os.path.join(pkg, 'launch', 'eurobot_world.launch.py')
    navegacion = os.path.join(pkg, 'launch', 'navigation.launch.py')

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true', description='Abrir RViz'),

        # 1. Simulacion: robot en el centro mirando al amarillo, con nuestro ArUco (56).
        #    Dentro de un grupo para que sus parametros (p. ej. params_file de Gazebo)
        #    no se mezclen con los de Nav2.
        GroupAction([IncludeLaunchDescription(
            PythonLaunchDescriptionSource(mundo),
            launch_arguments={'aruco': '56'}.items())]),

        # 2. Nav2 con el mapa del tablero (cuando Gazebo ya ha arrancado)
        TimerAction(period=10.0, actions=[GroupAction([IncludeLaunchDescription(
            PythonLaunchDescriptionSource(navegacion),
            launch_arguments={
                'map': os.path.join(pkg, 'maps', 'eurobot.yaml'),
                'params_file': os.path.join(pkg, 'config', 'nav2_params.yaml'),
                'use_sim_time': 'true',
                'rviz': LaunchConfiguration('rviz'),
            }.items())])]),

        # 3. Ruta por los ArUco (cuando Nav2 ya esta activo)
        TimerAction(period=25.0, actions=[ExecuteProcess(
            cmd=['python3', '-u', os.path.join(AQUI, 'aruco_tour.py')],
            cwd=AQUI, output='screen')]),
    ])
