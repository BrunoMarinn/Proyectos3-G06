import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import LaunchConfigurationEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

# PBI 4.4: un unico launch para todas las demos del Sprint 4.
#
#   ros2 launch ./demo.launch.py demo:=camara        PBI 4.1  camara cenital por USB
#   ros2 launch ./demo.launch.py demo:=odom_sim      PBI 4.2  odometria, simulacion
#   ros2 launch ./demo.launch.py demo:=odom_real     PBI 4.2  odometria, robot real
#   ros2 launch ./demo.launch.py demo:=vision_sim    PBI 4.3  vision, simulacion
#   ros2 launch ./demo.launch.py demo:=vision_real   PBI 4.3  vision, robot real
#
# camara: si la camara cenital no es la 0, anadir  usb:=1  (o 2, ...)

AQUI = os.path.dirname(os.path.abspath(__file__))  # carpeta Sprint4
DEMOS = ['camara', 'odom_sim', 'odom_real', 'vision_sim', 'vision_real']


def incluir(demo):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(AQUI, f'{demo}.launch.py')),
        condition=LaunchConfigurationEquals('demo', demo))


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('demo', choices=DEMOS, description='Demo a lanzar'),
        DeclareLaunchArgument('usb', default_value='0', description='Numero de la camara USB'),

        # PBI 4.1: detector de ArUco con la camara cenital conectada por USB
        ExecuteProcess(
            cmd=['python3', '-u', os.path.join(AQUI, 'aruco_camara.py'),
                 '--usb', LaunchConfiguration('usb')],
            cwd=AQUI, output='screen',
            condition=LaunchConfigurationEquals('demo', 'camara')),

        incluir('odom_sim'),
        incluir('odom_real'),
        incluir('vision_sim'),
        incluir('vision_real'),
    ])
