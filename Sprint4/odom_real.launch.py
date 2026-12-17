import os
from glob import glob
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, GroupAction,
                            IncludeLaunchDescription, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace, SetRemap

# PBI 4.2 en el robot real: ruta por los ArUco SOLO con odometria (Nav2, sin camara).
# Antes de lanzar: export ROS_DOMAIN_ID=28 y ROS_LOCALHOST_ONLY=0
# El robot tiene que estar en el CENTRO del tablero MIRANDO AL AMARILLO al lanzar.
# Uso:  ros2 launch ./odom_real.launch.py              (todo)
#       ros2 launch ./odom_real.launch.py ruta:=false  (todo menos aruco_tour.py, para pruebas)

AQUI = os.path.dirname(os.path.abspath(__file__))  # carpeta Sprint4
NS = 'robot6'                                        # numero de grupo (G06)

# Posicion inicial del robot en el tablero: centro, mirando al amarillo
X0, Y0, YAW0 = '1.5', '1.0', '3.14159'

# Todo lo de nuestro robot va dentro de /robot6, incluida la TF y la odometria,
# para no mezclarse con los robots de los otros grupos.
REMAPS_TF = [('/tf', f'/{NS}/tf'), ('/tf_static', f'/{NS}/tf_static')]


def generate_launch_description():
    share = get_package_share_directory('jetbot_pro_ros2')
    driver = glob(os.path.join(share, '**', 'jetbot.py'), recursive=True)[0]
    nav2 = os.path.join(get_package_share_directory('nav2_bringup'),
                        'launch', 'navigation_launch.py')
    mapa = os.path.join(AQUI, 'eurobot_gazebo', 'maps', 'eurobot.yaml')
    params = os.path.join(AQUI, 'nav2_real.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('ruta', default_value='true',
                              description='Lanzar tambien aruco_tour.py'),

        # 1. Driver del profe dentro de /robot6 (con su TF y su odometria)
        GroupAction([
            PushRosNamespace(NS),
            SetRemap(src='/cmd_vel', dst=f'/{NS}/cmd_vel'),
            SetRemap(src='/tf', dst=f'/{NS}/tf'),
            SetRemap(src='/tf_static', dst=f'/{NS}/tf_static'),
            SetRemap(src='/wheel/odometry', dst=f'/{NS}/wheel/odometry'),
            SetRemap(src='/imu/data', dst=f'/{NS}/imu/data'),
            SetRemap(src='/odom', dst=f'/{NS}/odom'),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(driver)),
        ]),

        # 2. Mapa del tablero y posicion inicial (map -> odom fija)
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             namespace=NS, output='screen', remappings=REMAPS_TF,
             parameters=[{'yaml_filename': mapa, 'use_sim_time': False}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_map', namespace=NS, output='screen',
             parameters=[{'use_sim_time': False, 'autostart': True,
                          'node_names': ['map_server']}]),
        Node(package='tf2_ros', executable='static_transform_publisher', name='map_to_odom',
             namespace=NS, output='screen', remappings=REMAPS_TF,
             arguments=['--x', X0, '--y', Y0, '--yaw', YAW0,
                        '--frame-id', 'map', '--child-frame-id', 'odom']),

        # 3. Nav2 dentro de /robot6 (publica en /robot6/cmd_vel).
        #    En Humble, navigation_launch.py no mete sus nodos en el namespace aunque se le
        #    pase: hay que hacerlo con PushRosNamespace (como en el bringup de Nav2).
        TimerAction(period=8.0, actions=[GroupAction([
            PushRosNamespace(NS),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(nav2),
                launch_arguments={'namespace': NS, 'use_sim_time': 'false',
                                  'params_file': params, 'autostart': 'true'}.items()),
        ])]),

        # 4. Ruta por los ArUco
        TimerAction(period=25.0, actions=[ExecuteProcess(
            cmd=['python3', '-u', os.path.join(AQUI, 'aruco_tour.py'),
                 '--ros-args', '-r', f'__ns:=/{NS}'],
            cwd=AQUI, output='screen',
            condition=IfCondition(LaunchConfiguration('ruta')))]),
    ])
