import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, ExecuteProcess, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource

AQUI = os.path.dirname(os.path.abspath(__file__))  # carpeta Sprint4


def nodo(script):
    # -u: para que los print salgan al momento en la terminal
    return ExecuteProcess(cmd=['python3', '-u', os.path.join(AQUI, script)],
                          cwd=AQUI, output='screen')


def generate_launch_description():
    mundo = os.path.join(get_package_share_directory('eurobot_gazebo'),
                         'launch', 'eurobot_world.launch.py')
    return LaunchDescription([
        # 1. Simulacion con nuestro ArUco (G06 -> 56)
        IncludeLaunchDescription(PythonLaunchDescriptionSource(mundo),
                                 launch_arguments={'aruco': '56'}.items()),
        # 2. Detector de ArUco (cuando Gazebo ya ha arrancado)
        TimerAction(period=10.0, actions=[nodo('aruco_camara.py')]),
        # 3. Control por vision
        TimerAction(period=15.0, actions=[nodo('aruco_servo.py')]),
    ])
